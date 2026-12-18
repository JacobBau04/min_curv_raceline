#!/usr/bin/env python3
"""Raceline Studio for min_curv_raceline: a web UI around the same optimizer.

Run (no ROS, no Flask: Python's own http.server; same packages as the command line tool):
    cd ~/f1tenth_ws/src/min_curv_raceline
    python3 -m min_curv_raceline.studio                 # http://localhost:5051
    python3 -m min_curv_raceline.studio --port 5070 --no-browser
    python3 -m min_curv_raceline.studio --host 0.0.0.0  # reachable from other machines
    python3 -m min_curv_raceline.studio --maps-dir ~/maps   # more maps for "New centerline"
    python3 -m min_curv_raceline.studio --preset race3_final_s36_m40_mu32_v52_b20   # open another

What it does
  * loads a params preset from config/ into a form (vehicle, limits, discretization,
    optimizer, centerline CSV, map), shows the derived limits (a_y, kappa_max, min radius)
  * Run: the optimizer runs in a separate process (one run ~1 min on the Jetson); its
    console output streams into the Log tab; Cancel stops it
  * shows the result on the map (line coloured by speed, usable band, centerline, start),
    speed / curvature / offset / clearance charts, lap time
  * loads saved racelines (racelines/ and the MPPI waypoints folder) as overlays to compare
  * New centerline: map -> make_centerline/make_seed_from_map.py -> make_centerline.py
    (--track custom), for tracks that are one closed loop around one inner wall; writes
    make_centerline/<name>_centerline.csv, <name>_blocked.yaml/.pgm, <name>_seed.csv and a plot
  * Save writes the same files as the command line, under a name you choose:
      config/params_<name>.yaml                       (re-run it with --params)
      racelines/<name>.csv                            (RoboRacer MPPI 9-column format)
      racelines/full_racelines/<name>_raceline.csv    (TUM style)
      racelines/<name>_raceline.png                   (2x2 overview plot)
      <waypoints_dir>/<name>.csv                      (Lab 7 MPC format, off by default)
    and can copy the MPPI csv into a waypoints folder of the race code.
    Existing files are only overwritten after you confirm.
"""
import argparse
import glob
import io
import json
import os
import pickle
import re
import shutil
import subprocess
import sys
import tempfile
import threading
import time
import uuid
import webbrowser
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

import numpy as np
import yaml

from min_curv_raceline.paths import expand_path, tilde as _tilde

PKG_DIR = Path(__file__).resolve().parent          # .../min_curv_raceline/min_curv_raceline
REPO = PKG_DIR.parent                               # .../min_curv_raceline
CONFIG_DIR = REPO / 'config'
CENTER_DIR = REPO / 'make_centerline'
RACELINE_DIR = REPO / 'racelines'
STATIC_DIR = PKG_DIR / 'studio_static'
# The race code's waypoints folder (browsed, and the default copy target): the first that exists.
MPPI_WAYPOINTS_CANDIDATES = [
    '~/f1tenth_gpu_ws/src/RoboRacer_B_est/mppi_bringup/waypoints',   # the car
    '~/f1tenth_gpu_ws/src/RoboRacer/mppi_bringup/waypoints',         # README layout
    '~/f1tenth_ws/src/RoboRacer/mppi_bringup/waypoints',
]
# The preset the page opens with: the race-3 track (race3_final) with the race-day settings.
DEFAULT_PRESET = 'params_race3_final_s36_m40_mu32_v54_b20.yaml'
START_PRESET = DEFAULT_PRESET                      # set again in main() (--preset)
DEFAULT_MPPI_WAYPOINTS = next((c for c in MPPI_WAYPOINTS_CANDIDATES
                               if os.path.isdir(os.path.expanduser(c))),
                              MPPI_WAYPOINTS_CANDIDATES[0])

# Gravity is not a form field: every run uses this, and it is written into the saved YAML
# (limits.g) so the command line tool reads the same value.
G = 9.81
# Form fields and their types: values from the browser are coerced to these, so the saved
# YAML and the CSV header line look the same as from a hand-written params file.
FIELDS = {
    'vehicle': {'width': float, 'wheelbase': float, 'max_steer': float, 'safety_margin': float},
    'limits': {'mu': float, 'a_x_max': float, 'a_brake_max': float, 'v_max': float},
    'discretization': {'ds_opt': float, 'ds_out': float, 'smoothing_sigma': float},
    'optimizer': {'max_iters': int, 'tol': float, 'clearance_repairs': int},
}
NAME_RE = re.compile(r'^[A-Za-z0-9][A-Za-z0-9_.\-]{0,120}$')
JOB_ROOT = Path(tempfile.mkdtemp(prefix='raceline_studio_'))
MPPI_WAYPOINTS = Path(os.path.expanduser(DEFAULT_MPPI_WAYPOINTS))   # set again in main()


# ═══════════════════════════════════════════════════════════════════════════════════════
# Worker side: runs in its own process (python -m min_curv_raceline.studio --worker DIR)
# ═══════════════════════════════════════════════════════════════════════════════════════
def _r(a, nd=4):
    """numpy -> JSON list, rounded; NaN/inf -> None."""
    a = np.round(np.asarray(a, dtype=float), nd)
    return [None if not np.isfinite(x) else float(x) for x in a.ravel()]


def worker_run(job_dir):
    """Generate one raceline: job_dir/params.json -> res.pkl (for Save) + result.json (UI)."""
    from min_curv_raceline import min_curv_raceline as mcr
    job_dir = Path(job_dir)
    prm = json.loads((job_dir / 'params.json').read_text())

    def log(msg):
        print(msg, flush=True)

    try:
        res = mcr.generate(prm, log=log)
    except mcr.RacelineError as e:
        print(f'ERROR: {e}', flush=True)
        sys.exit(2)
    with open(job_dir / 'res.pkl', 'wb') as f:
        pickle.dump(res, f)

    p, n = res['p'], res['n']
    lo, hi = res['alpha_lo'], res['alpha_hi']
    band_lo = p + lo[:, None] * n
    band_hi = p + hi[:, None] * n
    v, kappa = res['v'], res['kappa']
    out = dict(
        lap_time=float(res['t_lap']), length=float(res['length']), n_out=int(len(res['s'])),
        v_min=float(v.min()), v_max=float(v.max()), kappa_abs_max=float(np.abs(kappa).max()),
        kappa_limit=float(res['kappa_max']), a_y_max=float(res['a_y_max']),
        shrink=float(res['shrink']),
        min_clear=None if res['clear'] is None else float(res['clear'].min()),
        s=_r(res['s']), x=_r(res['xy'][:, 0]), y=_r(res['xy'][:, 1]), psi=_r(res['psi']),
        kappa=_r(kappa), v=_r(v), ax=_r(res['a_x']),
        clear=None if res['clear'] is None else _r(res['clear']),
        center=dict(x=_r(p[:, 0]), y=_r(p[:, 1])),
        band=dict(lo_x=_r(band_lo[:, 0]), lo_y=_r(band_lo[:, 1]),
                  hi_x=_r(band_hi[:, 0]), hi_y=_r(band_hi[:, 1])),
        alpha=_r(res['alpha']), alpha_lo=_r(lo), alpha_hi=_r(hi),
        walls=None if res['cmap'] is not None else
        [dict(x=_r(w[:, 0]), y=_r(w[:, 1])) for w in res['walls']],
    )
    (job_dir / 'result.json').write_text(json.dumps(out))
    print('done', flush=True)


def worker_save(job_dir, spec_path):
    """Write the files listed in spec (made by the server's /api/save) from res.pkl."""
    from min_curv_raceline import min_curv_raceline as mcr
    spec = json.loads(Path(spec_path).read_text())
    with open(Path(job_dir) / 'res.pkl', 'rb') as f:
        res = pickle.load(f)
    info = mcr.info_line(res['prm'], res, spec['params_name'])
    mcr.write_outputs(res, info, tum_path=spec.get('tum'), mpc_path=spec.get('mpc'),
                      lev_path=spec.get('lev'))
    if spec.get('png'):
        os.environ.setdefault('MPLBACKEND', 'Agg')
        mcr.plot(res, spec['png'], show=False)
        print(f'wrote {spec["png"]}')


def worker_centerline(job_dir):
    """Map -> seed loop -> centerline, with the two make_centerline/ scripts run in this
    process (so Cancel stops everything): job_dir/params.json -> result.json.
    Everything is written to job_dir/out first and moved into make_centerline/ only when
    both steps worked, so a failed build leaves nothing behind."""
    import runpy
    job_dir = Path(job_dir)
    prm = json.loads((job_dir / 'params.json').read_text())
    name, map_yaml = prm['name'], prm['map_yaml']
    tmp = job_dir / 'out'
    tmp.mkdir()
    seed_csv = tmp / f'{name}_seed.csv'

    def script(path, argv):
        print(f'\n$ python {Path(path).name} ' + ' '.join(argv[1:]), flush=True)
        old = sys.argv
        sys.argv = [str(path)] + argv[1:]
        try:
            runpy.run_path(str(path), run_name='__main__')
        except SystemExit as e:
            if e.code not in (None, 0):
                print(e.code if isinstance(e.code, str) else f'ERROR: exit code {e.code}',
                      flush=True)
                sys.exit(2)
        finally:
            sys.argv = old

    argv = ['seed', map_yaml, str(seed_csv)]
    if prm.get('cut_x') is not None:
        argv += ['--cut-x', str(prm['cut_x'])]
    script(CENTER_DIR / 'make_seed_from_map.py', argv)
    argv = ['centerline', '--track', 'custom', '--map', map_yaml, '--seed', str(seed_csv),
            '--name', name, '--out-dir', str(tmp), '--cap', str(prm.get('cap', 1.5))]
    if prm.get('start'):
        argv += ['--start'] + [str(v) for v in prm['start']]
    script(CENTER_DIR / 'make_centerline.py', argv)
    for f in sorted(tmp.iterdir()):
        shutil.move(str(f), str(CENTER_DIR / f.name))
        print(f'saved {CENTER_DIR / f.name}', flush=True)
    seed_csv = CENTER_DIR / seed_csv.name
    out = dict(centerline=_tilde(CENTER_DIR / f'{name}_centerline.csv'),
               map=_tilde(CENTER_DIR / f'{name}_blocked.yaml'),
               png=_tilde(CENTER_DIR / f'{name}_centerline.png'),
               seed=_tilde(seed_csv))
    (job_dir / 'result.json').write_text(json.dumps(out))
    print('done', flush=True)


# ═══════════════════════════════════════════════════════════════════════════════════════
# Server side
# ═══════════════════════════════════════════════════════════════════════════════════════
class Job:
    """One background run in its own process: the optimizer (kind 'run', worker_run) or a
    centerline build (kind 'centerline', worker_centerline). Its console output is kept for
    the Log tab; result.json is read when it ends."""

    def __init__(self, prm, kind='run'):
        self.id = uuid.uuid4().hex[:12]
        self.kind = kind
        self.dir = JOB_ROOT / self.id
        self.dir.mkdir(parents=True)
        self.prm = prm
        self.log = []
        self.state = 'running'          # running | done | error | cancelled
        self.result = None
        self.started = time.time()
        self.elapsed = None
        (self.dir / 'params.json').write_text(json.dumps(prm))
        flag = '--worker' if kind == 'run' else '--centerline-worker'
        self.proc = subprocess.Popen(
            [sys.executable, '-u', '-m', 'min_curv_raceline.studio', flag, str(self.dir)],
            cwd=str(REPO), stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
            encoding='utf-8', errors='replace', env=_child_env())
        threading.Thread(target=self._pump, daemon=True).start()

    def _pump(self):
        for line in self.proc.stdout:
            self.log.append(_tilde_line(line.rstrip('\n')))
        code = self.proc.wait()
        self.elapsed = time.time() - self.started
        if self.state == 'cancelled':
            return
        if code == 0 and (self.dir / 'result.json').exists():
            self.result = json.loads((self.dir / 'result.json').read_text())
            self.state = 'done'
        else:
            self.state = 'error'
            if not any(l.startswith(('ERROR', 'Traceback', '!!')) for l in self.log):
                what = 'optimizer' if self.kind == 'run' else 'centerline build'
                self.log.append(f'ERROR: {what} exited with code {code}')

    def cancel(self):
        if self.state == 'running':
            self.state = 'cancelled'
            self.proc.terminate()
            self.log.append('cancelled')


JOBS = {}
JOBS_LOCK = threading.Lock()
SESSION_MAPS = set()        # map yamls typed into "New centerline" this session
# Where to look for maps to build a centerline from (globs, ~ allowed); --maps-dir adds more.
MAP_SEARCH = [
    '~/f1tenth_gpu_ws/src/*/mppi_bringup/maps/*.yaml',
    '~/f1tenth_gpu_ws/src/*/particle_filter/maps/*.yaml',
    '~/f1tenth_ws/src/*/mppi_bringup/maps/*.yaml',
    '~/f1tenth_ws/src/*/particle_filter/maps/*.yaml',
    '~/f1tenth_ws/src/particle_filter/maps/*.yaml',
    '~/sim_ws/src/f1tenth_gym_ros/maps/*.yaml',
]
SAVE_LOCK = threading.Lock()
CMAP_CACHE = {}


def _child_env():
    env = dict(os.environ)
    env['MPLBACKEND'] = 'Agg'
    env['PYTHONIOENCODING'] = 'utf-8'
    # The source tree first, so a stale installed copy of the package can't shadow it.
    env['PYTHONPATH'] = str(REPO) + (os.pathsep + env['PYTHONPATH'] if env.get('PYTHONPATH')
                                     else '')
    return env


def _list_presets():
    """Presets by name (the name encodes the settings, so related ones sit together), each
    with the inputs it names that are not on this machine."""
    out = []
    for p in sorted(CONFIG_DIR.glob('*.yaml')):
        try:
            prm = yaml.safe_load(p.read_text()) or {}
        except yaml.YAMLError:
            prm = {}
        missing = [str(prm.get(k)) for k in ('track_csv', 'map_yaml')
                   if prm.get(k) and not os.path.isfile(expand_path(prm[k]))]
        if not prm.get('track_csv'):
            missing.append('track_csv (not set)')
        out.append(dict(name=p.name, mtime=p.stat().st_mtime, missing=missing))
    return out


def _read_params(name):
    path = CONFIG_DIR / name
    if not NAME_RE.match(name) or not path.is_file():
        raise ValueError(f'no preset {name!r} in {_tilde(CONFIG_DIR)}')
    return yaml.safe_load(path.read_text())


def _is_map_yaml(y):
    try:
        meta = yaml.safe_load(Path(y).read_text()) or {}
    except (yaml.YAMLError, OSError, UnicodeDecodeError):
        return False
    return isinstance(meta, dict) and 'image' in meta and 'resolution' in meta and \
        (Path(y).parent / str(meta['image'])).is_file()


def _source_maps():
    """Map YAMLs of the race code (and anything typed in this session) to build a centerline
    from: the folders in MAP_SEARCH, newest first."""
    found = []
    for pattern in MAP_SEARCH:
        found += [Path(p) for p in glob.glob(os.path.expanduser(pattern))]
    found += [Path(p) for p in SESSION_MAPS]
    seen, out = set(), []
    for p in sorted(found, key=lambda p: -p.stat().st_mtime if p.exists() else 0):
        p = p.resolve()
        if str(p) not in seen and _is_map_yaml(p):
            seen.add(str(p))
            out.append(p)
    return out


def _known_paths(kind, sources=True):
    """Centerline CSVs ('centerline') or map YAMLs ('map'): make_centerline/ plus every one
    a preset refers to (plus, for maps, the source maps unless sources=False). Only these
    are offered and served."""
    out = []
    if kind == 'centerline':
        out += sorted(CENTER_DIR.glob('*_centerline.csv'))
    else:
        out += [y for y in sorted(CENTER_DIR.glob('*.yaml')) if _is_map_yaml(y)]
        if sources:
            out += _source_maps()
    key = 'track_csv' if kind == 'centerline' else 'map_yaml'
    for p in CONFIG_DIR.glob('*.yaml'):
        try:
            v = (yaml.safe_load(p.read_text()) or {}).get(key)
        except yaml.YAMLError:
            continue
        if v:
            out.append(Path(expand_path(v)))
    seen, res = set(), []
    for p in out:
        p = p.resolve() if p.exists() else p
        if str(p) not in seen:
            seen.add(str(p))
            res.append(p)
    return res


def _check_known(path, kind):
    p = Path(expand_path(path))
    p = p.resolve() if p.exists() else p
    if not p.is_file():
        raise ValueError(f'{kind} file not found on this machine: {path}')
    if str(p) not in {str(k) for k in _known_paths(kind)}:
        raise ValueError(f'unknown {kind} file: {path}')
    return p


def _raceline_roots():
    return {'racelines': RACELINE_DIR, 'mppi waypoints': MPPI_WAYPOINTS}


def _list_racelines():
    """{root: [relative csv paths]} for the file browser; newest first within a folder."""
    tree = {}
    for label, root in _raceline_roots().items():
        if not root.is_dir():
            continue
        files = [p for p in root.rglob('*.csv') if p.is_file()]
        files.sort(key=lambda p: (p.parent.relative_to(root).as_posix(), -p.stat().st_mtime))
        tree[label] = dict(path=_tilde(root),
                           files=[p.relative_to(root).as_posix() for p in files])
    return tree


def _resolve_raceline(root_label, rel):
    roots = _raceline_roots()
    if root_label not in roots:
        raise ValueError(f'unknown folder {root_label!r}')
    root = roots[root_label].resolve()
    p = (root / rel).resolve()
    if root not in p.parents or p.suffix != '.csv' or not p.is_file():
        raise ValueError(f'not a raceline csv: {rel}')
    return p


def _parse_raceline(path):
    """Read a raceline CSV: 9-col MPPI, 7-col TUM (';'), or 4-col MPC / pure pursuit (',')."""
    header = []
    with open(path) as f:
        for line in f:
            if line.startswith('#'):
                header.append(line[1:].strip())
            elif line.strip():
                first = line
                break
        else:
            raise ValueError('no data rows')
    delim = ';' if ';' in first else ','
    data = np.loadtxt(path, delimiter=delim, comments='#', ndmin=2)
    ncol = data.shape[1]
    info = next((h for h in header if ':' in h and ('lap' in h or 'rows' in h)), '')
    out = dict(header=header, info=info, ncol=int(ncol))
    if ncol >= 7:
        s, x, y, psi, kappa, v, ax = (data[:, i] for i in range(7))
        if ncol >= 9:
            out['w_right'], out['w_left'] = _r(data[:, 7]), _r(data[:, 8])
    elif ncol >= 3:
        x, y = data[:, 0], data[:, 1]
        psi = data[:, 2] if ncol >= 3 else None
        v = data[:, 3] if ncol >= 4 else np.zeros(len(x))
        seg = np.hypot(np.diff(x, append=x[:1]), np.diff(y, append=y[:1]))
        s = np.concatenate([[0.0], np.cumsum(seg[:-1])])
        dpsi = np.diff(np.unwrap(psi), append=np.unwrap(psi)[:1] + 0.0)
        dpsi = (dpsi + np.pi) % (2 * np.pi) - np.pi
        kappa = np.divide(dpsi, seg, out=np.zeros_like(seg), where=seg > 1e-6)
        ax = np.zeros(len(x))
    else:
        raise ValueError(f'{ncol} columns: not a raceline')
    seg = np.hypot(np.diff(x, append=x[:1]), np.diff(y, append=y[:1]))
    vv = np.maximum(v, 1e-3)
    vn = np.roll(vv, -1)
    lap = float(np.sum(2.0 * seg / (vv + vn))) if np.all(v > 0) else None
    m = re.search(r'predicted lap ([0-9.]+) s', ' '.join(header))
    out.update(s=_r(s), x=_r(x), y=_r(y), psi=_r(psi), kappa=_r(kappa), v=_r(v), ax=_r(ax),
               lap_time=lap, predicted_lap=float(m.group(1)) if m else None,
               length=float(np.sum(seg)), n_out=int(len(x)),
               v_min=float(np.min(v)), v_max=float(np.max(v)),
               kappa_abs_max=float(np.max(np.abs(kappa))))
    m = re.search(r'params=([^\s,]+\.yaml)', ' '.join(header))
    if m and (CONFIG_DIR / m.group(1)).is_file():
        out['params'] = m.group(1)
    return out


def _clearance_for(map_yaml, x, y):
    """Wall clearance of loaded points on the chosen map (cached distance field)."""
    from min_curv_raceline import track_map
    key = str(map_yaml)
    if key not in CMAP_CACHE:
        CMAP_CACHE[key] = track_map.ClearanceMap(key)
    xy = np.column_stack([np.asarray(x, float), np.asarray(y, float)])
    return CMAP_CACHE[key].clearance(xy)


def _map_meta(yaml_path):
    meta = yaml.safe_load(Path(yaml_path).read_text())
    img = Path(yaml_path).parent / meta['image']
    from PIL import Image
    with Image.open(img) as im:
        w, h = im.size
    return dict(resolution=float(meta['resolution']), origin=[float(v) for v in meta['origin'][:2]],
                width=w, height=h, image=_tilde(img))


def _map_png(yaml_path):
    from PIL import Image
    meta = yaml.safe_load(Path(yaml_path).read_text())
    img = Path(yaml_path).parent / meta['image']
    buf = io.BytesIO()
    with Image.open(img) as im:
        im.convert('L').save(buf, format='PNG')
    return buf.getvalue()


def _centerline(path):
    data = np.loadtxt(path, delimiter=',', comments='#', ndmin=2)
    return dict(x=_r(data[:, 0]), y=_r(data[:, 1]),
                w_right=_r(data[:, 2]) if data.shape[1] > 2 else None,
                w_left=_r(data[:, 3]) if data.shape[1] > 3 else None)


def _clean_params(form):
    """Browser form -> params dict with the YAML's types. Unknown keys are dropped."""
    prm = {}
    for group, fields in FIELDS.items():
        g = form.get(group) or {}
        prm[group] = {}
        for k, typ in fields.items():
            if k not in g or g[k] is None or g[k] == '':
                raise ValueError(f'{group}.{k} is missing')
            val = float(g[k])
            if not np.isfinite(val):
                raise ValueError(f'{group}.{k} is not a number')
            prm[group][k] = int(round(val)) if typ is int else float(round(val, 6))
    lim = prm['limits']           # g goes back in after mu, where the YAML files have it
    prm['limits'] = dict(mu=lim['mu'], g=G, **{k: v for k, v in lim.items() if k != 'mu'})
    track_csv = _check_known(form.get('track_csv', ''), 'centerline')
    prm['track_csv'] = _tilde(track_csv)
    prm['map_yaml'] = _tilde(_check_known(form['map_yaml'], 'map')) if form.get('map_yaml') else ''
    for k in ('output_dir', 'waypoints_dir'):
        prm[k] = str(form.get(k) or '')
    prm['write_mpc_csv'] = bool(form.get('write_mpc_csv', False))
    lim, veh, disc = prm['limits'], prm['vehicle'], prm['discretization']
    if lim['mu'] <= 0 or lim['a_x_max'] <= 0 or lim['a_brake_max'] <= 0:
        raise ValueError('mu, a_x_max and a_brake_max must be > 0')
    if lim['v_max'] <= 0 or veh['wheelbase'] <= 0 or not 0 < veh['max_steer'] < 1.5:
        raise ValueError('v_max and wheelbase must be > 0, max_steer in (0, 1.5) rad')
    if disc['ds_opt'] < 0.05 or disc['ds_out'] < 0.01:
        raise ValueError('ds_opt must be >= 0.05 m (the QP is dense) and ds_out >= 0.01 m')
    if prm['optimizer']['max_iters'] < 1:
        raise ValueError('max_iters must be >= 1')
    return prm


def _params_yaml_text(prm, name, saved):
    """The YAML that reproduces this run from the command line."""
    doc = dict(track_csv=prm['track_csv'], map_yaml=prm['map_yaml'],
               output_dir=_tilde(RACELINE_DIR), output_name=name,
               waypoints_dir=_tilde(expand_path(prm['waypoints_dir'])) if prm.get('waypoints_dir')
               else _tilde(RACELINE_DIR),
               write_mpc_csv=bool(saved.get('mpc')))
    if saved.get('lev'):
        doc['lev_blocked_csv'] = _tilde(saved['lev'])
    for g in FIELDS:
        doc[g] = prm[g]
    head = (f'# Made with Raceline Studio (python3 -m min_curv_raceline.studio), '
            f'{datetime.now():%Y-%m-%d %H:%M}.\n'
            f'# Same result from the command line (writes the files below again):\n'
            f'#   cd {_tilde(REPO)}\n'
            f'#   python3 -m min_curv_raceline.min_curv_raceline --params config/params_{name}.yaml'
            f' --no-plot\n\n')
    return head + yaml.safe_dump(doc, sort_keys=False, default_flow_style=False)


def api_save(body):
    job = JOBS.get(body.get('job', ''))
    if job is None or job.state != 'done':
        raise ValueError('that run is gone or not finished: run it again')
    name = str(body.get('name', '')).strip()
    if name.endswith('.csv'):
        name = name[:-4]
    if not NAME_RE.match(name):
        raise ValueError('name: letters, digits, _ . - only (no folders)')
    want = body.get('outputs') or {}
    paths = {}
    if want.get('params'):
        paths['params'] = CONFIG_DIR / f'params_{name}.yaml'
    if want.get('lev'):
        paths['lev'] = RACELINE_DIR / f'{name}.csv'
    if want.get('tum'):
        paths['tum'] = RACELINE_DIR / 'full_racelines' / f'{name}_raceline.csv'
    if want.get('png'):
        paths['png'] = RACELINE_DIR / f'{name}_raceline.png'
    if want.get('mpc'):
        wp = job.prm.get('waypoints_dir')
        if not wp:
            raise ValueError('MPC csv: the preset has no waypoints_dir')
        paths['mpc'] = Path(expand_path(wp)) / f'{name}.csv'
    copy_dir = None
    if want.get('copy'):
        copy_dir = Path(expand_path(str(body.get('copy_dir', '')).strip()))
        if not copy_dir.is_dir():
            raise ValueError(f'copy folder does not exist: {copy_dir}')
        if not want.get('lev'):
            raise ValueError('copying needs the MPPI csv: tick it too')
        paths['copy'] = copy_dir / f'{name}.csv'
    if not paths:
        raise ValueError('nothing ticked to save')
    existing = [_tilde(p) for p in paths.values() if p.exists()]
    if existing and not body.get('overwrite'):
        return dict(exists=existing)

    with SAVE_LOCK:
        spec = dict(params_name=f'params_{name}.yaml',
                    **{k: str(paths[k]) for k in ('lev', 'tum', 'png', 'mpc') if k in paths})
        spec_path = job.dir / 'save.json'
        spec_path.write_text(json.dumps(spec))
        proc = subprocess.run(
            [sys.executable, '-m', 'min_curv_raceline.studio', '--save', str(job.dir),
             str(spec_path)], cwd=str(REPO), capture_output=True, text=True, env=_child_env(),
            timeout=300)
        log = (proc.stdout + proc.stderr).strip().splitlines()
        if proc.returncode != 0:
            return dict(error='save failed', log=log)
        if 'params' in paths:
            paths['params'].write_text(_params_yaml_text(job.prm, name, {k: str(v) for k, v in
                                                                      paths.items()}))
            log.append(f'wrote {paths["params"]}')
        if 'copy' in paths:
            shutil.copyfile(paths['lev'], paths['copy'])
            log.append(f'copied to {paths["copy"]}')
            log.append('  -> if this is a new file for the launch: colcon build --symlink-install '
                       '--packages-select mppi_bringup')
    return dict(written=[_tilde(p) for p in paths.values()], log=[_tilde_line(l) for l in log])


def api_add_map(body):
    """A map yaml typed by the user: check it and make it servable for this session."""
    p = Path(expand_path(str(body.get('path', '')).strip().strip('"')))
    if p.suffix.lower() not in ('.yaml', '.yml') or not p.is_file():
        raise ValueError(f'not a map .yaml file: {body.get("path")}')
    if not _is_map_yaml(p):
        raise ValueError(f'{p.name}: no image/resolution in it, or its image is missing')
    SESSION_MAPS.add(str(p.resolve()))
    return dict(path=_tilde(p.resolve()), name=p.name)


def api_centerline(body):
    """Start a centerline build (make_seed_from_map.py + make_centerline.py) on a map."""
    name = str(body.get('name', '')).strip()
    if not NAME_RE.match(name) or name.endswith(('_centerline', '_blocked', '_seed')):
        raise ValueError('name: letters, digits, _ . - only, like race3_final')
    map_yaml = _check_known(body.get('map_yaml', ''), 'map')
    prm = dict(name=name, map_yaml=str(map_yaml))
    for k in ('cut_x', 'cap'):
        v = body.get(k)
        if v not in (None, ''):
            v = float(v)
            if not np.isfinite(v):
                raise ValueError(f'{k} is not a number')
            prm[k] = v
    if prm.get('cap') is not None and not 0.3 <= prm['cap'] <= 10:
        raise ValueError('cap must be 0.3 .. 10 m')
    start = body.get('start')
    if start not in (None, '', []):
        start = [float(v) for v in start]
        if len(start) != 2 or not all(np.isfinite(start)):
            raise ValueError('start: x and y in metres')
        prm['start'] = start
    outs = [CENTER_DIR / f'{name}{suf}' for suf in
            ('_seed.csv', '_centerline.csv', '_centerline.png', '_blocked.yaml', '_blocked.pgm')]
    existing = [_tilde(p) for p in outs if p.exists()]
    if existing and not body.get('overwrite'):
        return dict(exists=existing)
    with JOBS_LOCK:
        if any(j.state == 'running' for j in JOBS.values()):
            raise ValueError('a run is already going: wait or cancel')
        job = Job(prm, kind='centerline')
        JOBS[job.id] = job
    return dict(job=job.id, params=prm)


def _tilde_line(line):
    home = os.path.expanduser('~')
    line = line.replace(home + os.sep, '~/').replace(home + '/', '~/')
    return line.replace('\\', '/') if os.sep == '\\' else line


class Handler(BaseHTTPRequestHandler):
    server_version = 'RacelineStudio/1.0'

    def log_message(self, fmt, *args):        # keep the terminal quiet
        pass

    # -- responses --
    def _send(self, code, body, ctype):
        self.send_response(code)
        self.send_header('Content-Type', ctype)
        self.send_header('Content-Length', str(len(body)))
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        self.wfile.write(body)

    def _json(self, obj, code=200):
        self._send(code, json.dumps(obj).encode(), 'application/json')

    def _body(self):
        n = int(self.headers.get('Content-Length') or 0)
        return json.loads(self.rfile.read(n) or b'{}')

    # -- routes --
    def do_GET(self):
        url = urlparse(self.path)
        q = {k: v[0] for k, v in parse_qs(url.query).items()}
        try:
            if url.path == '/':
                return self._send(200, (STATIC_DIR / 'index.html').read_bytes(),
                                  'text/html; charset=utf-8')
            if url.path.startswith('/static/'):
                name = url.path[len('/static/'):]
                f = STATIC_DIR / name
                if '/' in name or not f.is_file():
                    return self._send(404, b'not found', 'text/plain')
                ctype = {'.js': 'text/javascript', '.css': 'text/css'}.get(f.suffix, 'text/plain')
                return self._send(200, f.read_bytes(), ctype + '; charset=utf-8')
            if url.path == '/api/state':
                return self._json(dict(
                    presets=_list_presets(),
                    centerlines=[dict(path=_tilde(p), name=p.name) for p in
                                 _known_paths('centerline') if p.is_file()],
                    maps=[dict(path=_tilde(p), name=p.name) for p in
                          _known_paths('map', sources=False) if p.is_file()],
                    source_maps=[dict(path=_tilde(p), name=p.name) for p in _source_maps()],
                    racelines=_list_racelines(), repo=_tilde(REPO),
                    mppi_waypoints=_tilde(MPPI_WAYPOINTS),
                    start_preset=START_PRESET if (CONFIG_DIR / START_PRESET).is_file() else None))
            if url.path == '/api/preset':
                return self._json(_read_params(q.get('name', '')))
            if url.path == '/api/map':
                p = _check_known(q.get('path', ''), 'map')
                return self._json(_map_meta(p))
            if url.path == '/api/map.png':
                p = _check_known(q.get('path', ''), 'map')
                return self._send(200, _map_png(p), 'image/png')
            if url.path == '/api/centerline':
                return self._json(_centerline(_check_known(q.get('path', ''), 'centerline')))
            if url.path == '/api/raceline':
                p = _resolve_raceline(q.get('root', ''), q.get('rel', ''))
                out = _parse_raceline(p)
                out['name'] = p.stem
                out['path'] = _tilde(p)
                if q.get('map'):
                    clear = _clearance_for(_check_known(q['map'], 'map'), out['x'], out['y'])
                    out['clear'], out['min_clear'] = _r(clear), float(np.min(clear))
                return self._json(out)
            if url.path == '/api/job':
                job = JOBS.get(q.get('id', ''))
                if job is None:
                    return self._json(dict(error='no such run'), 404)
                since = int(q.get('since', 0))
                out = dict(state=job.state, kind=job.kind, log=job.log[since:], n=len(job.log),
                           elapsed=job.elapsed if job.elapsed is not None else
                           time.time() - job.started)
                if job.state == 'done' and q.get('result'):
                    out['result'] = job.result
                return self._json(out)
            return self._send(404, b'not found', 'text/plain')
        except (ValueError, KeyError, OSError, yaml.YAMLError) as e:
            return self._json(dict(error=str(e)), 400)

    def do_POST(self):
        url = urlparse(self.path)
        try:
            body = self._body()
            if url.path == '/api/run':
                prm = _clean_params(body)
                with JOBS_LOCK:
                    if any(j.state == 'running' for j in JOBS.values()):
                        return self._json(dict(error='a run is already going: wait or cancel'),
                                          409)
                    job = Job(prm)
                    JOBS[job.id] = job
                return self._json(dict(job=job.id, params=prm))
            if url.path == '/api/cancel':
                job = JOBS.get(body.get('job', ''))
                if job:
                    job.cancel()
                return self._json(dict(ok=True))
            if url.path == '/api/forget':
                job = JOBS.pop(body.get('job', ''), None)
                if job and job.state != 'running':
                    shutil.rmtree(job.dir, ignore_errors=True)
                return self._json(dict(ok=True))
            if url.path == '/api/save':
                return self._json(api_save(body))
            if url.path == '/api/add-map':
                return self._json(api_add_map(body))
            if url.path == '/api/centerline-run':
                return self._json(api_centerline(body))
            return self._send(404, b'not found', 'text/plain')
        except (ValueError, KeyError, OSError, json.JSONDecodeError, yaml.YAMLError,
                subprocess.TimeoutExpired) as e:
            return self._json(dict(error=str(e)), 400)


def main():
    global MPPI_WAYPOINTS, START_PRESET
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--port', type=int, default=5051)
    ap.add_argument('--host', default='127.0.0.1',
                    help='127.0.0.1 = this machine only (default); 0.0.0.0 = whole network')
    ap.add_argument('--no-browser', action='store_true', help="don't open a browser tab")
    ap.add_argument('--preset', default=DEFAULT_PRESET, metavar='FILE',
                    help=f'config/ preset to open with (default: {DEFAULT_PRESET})')
    ap.add_argument('--mppi-waypoints', default=DEFAULT_MPPI_WAYPOINTS,
                    help='race code waypoints folder: browsed, and the default copy target')
    ap.add_argument('--maps-dir', action='append', default=[], metavar='DIR',
                    help='another folder of map .yaml files for "New centerline" (repeatable)')
    ap.add_argument('--worker', metavar='DIR', help=argparse.SUPPRESS)
    ap.add_argument('--centerline-worker', metavar='DIR', help=argparse.SUPPRESS)
    ap.add_argument('--save', nargs=2, metavar=('DIR', 'SPEC'), help=argparse.SUPPRESS)
    args = ap.parse_args()
    if args.worker:
        return worker_run(args.worker)
    if args.centerline_worker:
        return worker_centerline(args.centerline_worker)
    if args.save:
        return worker_save(*args.save)

    MPPI_WAYPOINTS = Path(expand_path(args.mppi_waypoints))
    START_PRESET = Path(args.preset).name
    if not START_PRESET.endswith('.yaml'):
        START_PRESET += '.yaml'
    if not START_PRESET.startswith('params_') and not (CONFIG_DIR / START_PRESET).is_file():
        START_PRESET = 'params_' + START_PRESET
    if not (CONFIG_DIR / START_PRESET).is_file():
        print(f'  !! no preset {START_PRESET} in {_tilde(CONFIG_DIR)}: opening the newest one instead')
    MAP_SEARCH.extend(os.path.join(d, '*.yaml') for d in args.maps_dir)
    server = ThreadingHTTPServer((args.host, args.port), Handler)
    server.daemon_threads = True
    url = f'http://localhost:{args.port}'
    print(f'\n  Raceline Studio (min_curv_raceline) -> {url}\n'
          f'  repo: {_tilde(REPO)}\n  Ctrl+C to stop\n', flush=True)
    if not args.no_browser:
        threading.Timer(0.3, lambda: webbrowser.open(url)).start()
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        for job in JOBS.values():
            job.cancel()
        server.server_close()
        shutil.rmtree(JOB_ROOT, ignore_errors=True)


if __name__ == '__main__':
    main()
