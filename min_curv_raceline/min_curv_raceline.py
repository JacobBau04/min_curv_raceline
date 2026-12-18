"""Minimum-curvature raceline + speed profile for a closed track.

Run:  ros2 run min_curv_raceline min_curv_raceline [--track CSV] [--params YAML] [--no-plot]
Web UI (same optimizer, parameters + map + charts in a browser):
      cd ~/f1tenth_ws/src/min_curv_raceline && python3 -m min_curv_raceline.studio

Pipeline (matches the summary):
  Part 0  load centerline -> smooth + resample -> normals, widths -> alpha bounds -> checks
          (bounds from the map's distance field if map_yaml is set, else from the widths)
  Part A  iterate: freeze x', y' -> kappa = c + G alpha -> QP -> until alpha stops changing
          rebuild spline through the result -> resample -> s, psi, exact kappa
          map: check every output point's wall clearance; tighten bounds and re-solve if needed
  Part B  cornering cap -> forward pass -> backward pass -> a_x
  Output  TUM-style CSV, Lab 7 MPC CSV, plot

The work is split so the web UI (studio.py) can reuse it:
  generate(prm)       Parts 0, A, B -> dict of results (no files written)
  info_line(...)      the settings line that goes into every CSV header
  write_outputs(...)  the CSV files;  plot(...)  the PNG / plot window

Without ROS:  cd ~/f1tenth_ws/src/min_curv_raceline &&
              python3 -m min_curv_raceline.min_curv_raceline --params config/<file>.yaml --no-plot
"""
import argparse
import os
import sys

import numpy as np
import yaml

from min_curv_raceline import output, spline, track, track_map, velocity
from min_curv_raceline.paths import expand_path
from min_curv_raceline.qp import solve_min_curvature_qp


class RacelineError(Exception):
    """The settings or inputs can't give a raceline; the message says what to change."""


def default_params_path():
    from ament_index_python.packages import get_package_share_directory
    return os.path.join(get_package_share_directory('min_curv_raceline'), 'config',
                        'params.yaml')


def parse_args():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--params', help='YAML parameter file (default: installed config)')
    ap.add_argument('--track', help='centerline CSV [x, y, w_right, w_left] (overrides YAML)')
    ap.add_argument('--out-dir', help='output folder (overrides YAML)')
    ap.add_argument('--waypoints-dir', help='folder for the MPC csv <name>.csv (overrides YAML)')
    ap.add_argument('--name', help='output file prefix (overrides YAML)')
    ap.add_argument('--no-plot', action='store_true', help="don't open a plot window")
    return ap.parse_args()


def load_params(path):
    with open(os.path.expanduser(path)) as f:
        return yaml.safe_load(f)


def optimize_path(p, n, alpha_lo, alpha_hi, kappa_max, max_iters, tol, log=print):
    """Part A steps 3-5: sequential QP on the linearized curvature. Returns alpha (N,)."""
    # Sequential QP: kappa is linear in alpha only while the tangents x', y' are frozen.
    # Solve, freeze them again at the new alpha, repeat until alpha stops moving; then the
    # linearization is exact at the result.
    kp, kpp = spline.closed_spline_matrices(len(p))
    alpha = np.zeros(len(p))                       # first guess: the centerline
    log(f'{"iter":>4} {"sum k^2 before":>15} {"max|d alpha| [m]":>17} {"max|k_lin|":>11}')
    for it in range(1, max_iters + 1):
        c, G = spline.linearized_curvature(p, n, alpha, kp, kpp)
        cost_before = float(np.sum((c + G @ alpha) ** 2))
        alpha_new = solve_min_curvature_qp(c, G, alpha_lo, alpha_hi, kappa_max)
        alpha_new = np.asarray(alpha_new, dtype=float).reshape(-1)
        step = float(np.max(np.abs(alpha_new - alpha)))
        k_lin = float(np.max(np.abs(c + G @ alpha_new)))
        log(f'{it:>4} {cost_before:>15.4f} {step:>17.4f} {k_lin:>11.3f}')
        alpha = alpha_new
        if step < tol:
            log(f'converged after {it} iterations')
            break
    else:
        log(f'!! stopped at max_iters={max_iters} without reaching tol={tol} m')

    # Sanity check on whatever the QP returned.
    viol = max(float(np.max(alpha_lo - alpha)), float(np.max(alpha - alpha_hi)), 0.0)
    if viol > 1e-3:
        log(f'!! alpha violates its bounds by up to {viol:.3f} m: check your constraints')
    return alpha


def generate(prm, log=print):
    """Parts 0, A and B for one parameter dict (the YAML's contents). Writes no files.
    Returns a dict with the centerline, bounds, raceline and speed profile.
    Raises RacelineError when the track/settings can't give a line."""
    veh, lim, disc, opt = prm['vehicle'], prm['limits'], prm['discretization'], prm['optimizer']
    track_csv = expand_path(prm['track_csv'])

    a_y_max = lim['mu'] * lim['g']                 # tyre grip: |a_y| <= mu g
    # Kinematic bicycle: turning radius R = L / tan(delta), so |kappa| = 1/R <= tan(delta_max) / L
    kappa_max = np.tan(veh['max_steer']) / veh['wheelbase']
    log(f'track:  {track_csv}')
    log(f'a_y_max = {a_y_max:.2f} m/s^2, kappa_max = {kappa_max:.3f} 1/m '
        f'(min radius {1 / kappa_max:.2f} m)')

    # ---------------- Part 0: prepare the centerline ----------------
    xy_raw, wr_raw, wl_raw = track.load_centerline(track_csv)
    walls = track.wall_polylines(xy_raw, wr_raw, wl_raw)
    p, n, w_right, w_left, ds_opt = track.smooth_and_resample(
        xy_raw, wr_raw, wl_raw, disc['ds_opt'], disc['smoothing_sigma'])
    log(f'centerline: {len(xy_raw)} raw points -> {len(p)} points every {ds_opt:.3f} m')

    # alpha bounds: + is left. Keep half the car plus the margin away from each wall.
    shrink = veh['width'] / 2.0 + veh['safety_margin']
    alpha_hi = w_left - shrink
    alpha_lo = -(w_right - shrink)
    cmap = None
    map_yaml = prm.get('map_yaml')
    if map_yaml:
        # Distance field of the real map: catches walls in any direction, not just sideways.
        cmap = track_map.ClearanceMap(expand_path(map_yaml))
        lo_w, hi_w = alpha_lo, alpha_hi
        alpha_lo, alpha_hi = cmap.normal_bounds(p, n, shrink)
        if np.any(np.isnan(alpha_lo)):
            i = int(np.flatnonzero(np.isnan(alpha_lo))[0])
            raise RacelineError(
                f'map: no position along the normal at point {i} {p[i].round(2)} is '
                f'{shrink:.2f} m from every wall: lower safety_margin or check map_yaml')
        tighter = np.maximum(alpha_lo - lo_w, hi_w - alpha_hi)
        log(f'bounds from map {map_yaml}: tighter than the CSV widths at '
            f'{int(np.sum(tighter > 0.01))} of {len(p)} points (by up to {tighter.max():.3f} m)')
    if np.any(alpha_lo > alpha_hi):
        i = int(np.argmax(alpha_lo - alpha_hi))
        raise RacelineError(
            f'track too narrow at point {i} ({w_left[i] + w_right[i]:.2f} m wide) for '
            f'car width + 2 x margin = {2 * shrink:.2f} m')

    bad = track.find_crossing_normals(p, n, alpha_lo, alpha_hi)
    if len(bad):
        raise RacelineError(
            f'neighbouring normals cross inside the usable band at points {bad[:10]}: '
            'raise smoothing_sigma or ds_opt and try again')
    n_track = len(track.find_crossing_normals(p, n, -w_right, w_left))
    if n_track:
        log(f'note: {n_track} normal pairs cross within the full track width '
            '(outside the usable band, so harmless)')

    # ---------------- Part A: optimize the path ----------------
    # The bounds only hold at the optimization points; the spline between them can still get
    # too close to a wall. With a map, check every output point and, where it is too close,
    # tighten the bounds of the nearest optimization points (on the wall's side) and re-solve.
    max_repairs = int(opt.get('clearance_repairs', 5)) if cmap is not None else 0
    clear = None
    for attempt in range(max_repairs + 1):
        alpha = optimize_path(p, n, alpha_lo, alpha_hi, kappa_max, opt['max_iters'], opt['tol'],
                              log=log)
        r = p + alpha[:, None] * n
        s, xy, psi, kappa, length = spline.resample_closed_path(r, disc['ds_out'])
        if cmap is None:
            break
        clear = cmap.clearance(xy)
        bad = np.flatnonzero(clear < shrink - 0.005)
        log(f'clearance check: min {clear.min():.3f} m (need {shrink:.3f} m), '
            f'{len(bad)} of {len(xy)} output points too close')
        if len(bad) == 0:
            break
        if attempt == max_repairs:
            log(f'!! still too close after {max_repairs} repairs: raise clearance_repairs '
                'or lower ds_opt')
            break
        nearest = np.argmin(np.linalg.norm(xy[bad, None, :] - r[None, :, :], axis=2), axis=1)
        for j, i in zip(bad, nearest):
            deficit = shrink - clear[j] + 0.01
            for k in ((i - 1) % len(p), i, (i + 1) % len(p)):
                if cmap.wall_direction_sign(r[k], n[k]) > 0:     # wall on the left: lower top
                    alpha_hi[k] = min(alpha_hi[k], alpha[k] - deficit)
                else:                                            # wall on the right: raise bottom
                    alpha_lo[k] = max(alpha_lo[k], alpha[k] + deficit)
                if alpha_lo[k] > alpha_hi[k]:
                    alpha_lo[k] = alpha_hi[k] = 0.5 * (alpha_lo[k] + alpha_hi[k])
        log(f'repair {attempt + 1}: tightened bounds near {len(set(nearest))} points, re-solving')
    log(f'raceline: {length:.2f} m, {len(s)} points every {length / len(s):.3f} m, '
        f'max |kappa| = {np.max(np.abs(kappa)):.3f} 1/m')

    # ---------------- Part B: speed profile ----------------
    v, a_x, seg = velocity.speed_profile(xy, kappa, a_y_max, lim['a_x_max'],
                                         lim['a_brake_max'], lim['v_max'])
    t_lap = velocity.lap_time(v, seg)
    log(f'speed: {v.min():.2f} .. {v.max():.2f} m/s, a_x: {a_x.min():.2f} .. '
        f'{a_x.max():.2f} m/s^2, lap time ~ {t_lap:.2f} s')

    return dict(prm=prm, track_csv=track_csv, map_yaml=map_yaml, cmap=cmap, walls=walls,
                a_y_max=a_y_max, kappa_max=kappa_max, shrink=shrink,
                p=p, n=n, w_right=w_right, w_left=w_left, ds_opt=ds_opt,
                alpha=alpha, alpha_lo=alpha_lo, alpha_hi=alpha_hi,
                s=s, xy=xy, psi=psi, kappa=kappa, length=length, clear=clear,
                v=v, a_x=a_x, seg=seg, t_lap=t_lap)


def info_line(prm, res, params_name):
    """The settings that made this line, as one header line in every CSV (same style as
    Lab 7 tools/make_waypoints.py). The run recorder copies it into every run folder."""
    lim, disc, veh = prm['limits'], prm['discretization'], prm['vehicle']
    s, length = res['s'], res['length']
    return (f'min_curv_raceline: {len(s)} rows every {length / len(s):.3f} m, '
            f'mu={lim["mu"]} (a_y={res["a_y_max"]:.2f}), a_x={lim["a_x_max"]}, '
            f'a_brake={lim["a_brake_max"]}, v_max={lim["v_max"]}, '
            f'ds_opt={disc["ds_opt"]}, ds_out={disc["ds_out"]}, '
            f'sigma={disc["smoothing_sigma"]}, safety_margin={veh["safety_margin"]}, '
            f'predicted lap {res["t_lap"]:.2f} s, params={params_name}')


def lev_widths(res):
    """Track widths for the MPPI csv: distance along each output point's normal to the
    nearest wall on that side, measured on the map; without a map, NaN."""
    if res['cmap'] is None:
        nan = np.full(len(res['s']), np.nan)
        return nan, nan
    psi = res['psi']
    n_out = np.column_stack((-np.sin(psi), np.cos(psi)))          # + = left
    lo, hi = res['cmap'].normal_bounds(res['xy'], n_out, 0.01)
    return -lo, hi                                                  # w_right, w_left


def write_outputs(res, info, tum_path=None, mpc_path=None, lev_path=None, log=print):
    """Write the CSVs that have a path (None = skip). Existing files are overwritten."""
    s, xy, psi, kappa, v, a_x = (res[k] for k in ('s', 'xy', 'psi', 'kappa', 'v', 'a_x'))
    if tum_path:
        os.makedirs(os.path.dirname(tum_path), exist_ok=True)
        output.write_tum_csv(tum_path, s, xy, psi, kappa, v, a_x, info)
        log(f'wrote {tum_path}')
    if mpc_path:
        mpc_existed = os.path.exists(mpc_path)
        os.makedirs(os.path.dirname(mpc_path), exist_ok=True)
        output.write_mpc_csv(mpc_path, xy, psi, v, info)
        log(f'{"overwrote" if mpc_existed else "wrote"} {mpc_path}')
        log('  -> run  colcon build --packages-select mpc  so the MPC sees the new waypoints')
    if lev_path:
        # The RoboRacer MPPI format (lev_blocked.csv layout, 9 columns with track widths).
        w_right, w_left = lev_widths(res)
        os.makedirs(os.path.dirname(lev_path), exist_ok=True)
        output.write_lev_blocked_csv(lev_path, s, xy, psi, kappa, v, a_x, w_right, w_left, info)
        log(f'wrote {lev_path} (RoboRacer MPPI format)')


def plot(res, png_path, show):
    """2x2 overview PNG (and a window when show=True)."""
    cmap, xy = res['cmap'], res['xy']
    output.plot_results(
        png_path, show=show, walls=None if cmap else res['walls'], center=res['p'],
        background=cmap.crop(xy) if cmap else None,
        opt=dict(alpha=res['alpha'], lo=res['alpha_lo'], hi=res['alpha_hi']),
        out=dict(s=res['s'], xy=xy, v=res['v'], a_x=res['a_x'], kappa=res['kappa'],
                 lap_time=res['t_lap']),
        kappa_max=res['kappa_max'])


def main():
    args = parse_args()
    params_path = args.params or default_params_path()
    prm = load_params(params_path)
    if args.track:
        prm['track_csv'] = args.track
    out_dir = expand_path(args.out_dir or prm['output_dir'])
    name = args.name or prm['output_name']
    wp_dir = expand_path(args.waypoints_dir or prm['waypoints_dir'])

    print(f'params: {params_path}')
    try:
        res = generate(prm)
    except RacelineError as e:
        sys.exit(str(e))

    # ---------------- Output ----------------
    # Full TUM-style raceline -> <output_dir>/full_racelines/, plot -> <output_dir>/,
    # MPC csv -> the Lab 7 mpc/waypoints/ folder as <name>.csv, so the MPC loads it
    # with track:=<name>. An existing file with that name is overwritten.
    full_dir = os.path.join(out_dir, 'full_racelines')
    os.makedirs(full_dir, exist_ok=True)
    os.makedirs(wp_dir, exist_ok=True)
    tum_path = os.path.join(full_dir, f'{name}_raceline.csv')
    mpc_path = os.path.join(wp_dir, f'{name}.csv') if prm.get('write_mpc_csv', True) else None
    png_path = os.path.join(out_dir, f'{name}_raceline.png')
    # Optional: the RoboRacer MPPI format, 9 columns with track widths (needs map_yaml).
    lev_path = expand_path(prm['lev_blocked_csv']) if prm.get('lev_blocked_csv') else None
    info = info_line(prm, res, os.path.basename(params_path))
    write_outputs(res, info, tum_path=tum_path, mpc_path=mpc_path, lev_path=lev_path)

    plot(res, png_path, show=not args.no_plot)
    print(f'wrote {png_path}')


if __name__ == '__main__':
    main()
