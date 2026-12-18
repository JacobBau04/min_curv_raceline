#!/usr/bin/env python3
"""Build the centerline CSV that min_curv_raceline reads, for the track picked by TRACK.

Output columns: x, y, w_right, w_left  (map frame, metres, counter-clockwise, closed loop).
w_right / w_left = distance from the point to the wall on its right / left.

Tracks (set TRACK below, or pass --track):
  levine_2nd     particle_filter/maps/levine_2nd.yaml, seed = Lab 7 levine_real clicks,
                 side hallways closed off with LEVINE_BLOCK_SEGMENTS
  race1_cleaned  Lab 5 map/race1_cleaned.yaml, seed = Lab 5 waypoints/race1.csv,
                 nothing to close off (the walls already form a closed loop)
  race2          particle_filter/maps/race2_remapped_edited.yaml, seed = race2_seed.csv,
                 nothing to close off
  custom         any map that is one closed loop: --map, --seed (e.g. from
                 make_seed_from_map.py) and --name. Raceline Studio runs it this way.

Steps
  1. Block the side openings: copy the track's map and draw its block segments (world
     coordinates) across every hallway or alcove that branches off the loop. Saved as
     <track>_blocked.pgm/.yaml next to this script (a plain copy, minus noise specks, when
     the track has no segments). Only the raceline tool uses this copy; the particle filter
     keeps the full map.
  2. Seed: a path already driven on this map (first two columns of a CSV).
  3. Re-center: fit a closed spline, take a point every --ds metres, measure the distance
     to the wall on each side along the normal (capped at --cap so corners don't throw it
     off), move each point halfway between the walls (at corners and openings: half a
     hallway width from the near wall), smooth, repeat until the curve moves less than
     --tol between iterations.
  4. Write the CSV and a plot on the map to check by eye.

Run (from anywhere):
  python3 make_centerline.py                 # the track set in TRACK
  python3 make_centerline.py --track levine_2nd
  python3 make_centerline.py --help

Then point min_curv_raceline at the outputs, e.g. for race1_cleaned:
  track_csv: ~/f1tenth_ws/src/min_curv_raceline/make_centerline/race1_cleaned_centerline.csv
  map_yaml:  ~/f1tenth_ws/src/min_curv_raceline/make_centerline/race1_cleaned_blocked.yaml
"""
import argparse
import os

import numpy as np
import yaml
from PIL import Image, ImageDraw
from scipy.interpolate import splev, splprep
from scipy.spatial import cKDTree
from scipy.ndimage import distance_transform_edt, gaussian_filter1d, label

# Which track to build: a key of TRACKS (bottom of this block). Also the output file prefix.
TRACK = 'race3'

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.normpath(os.path.join(HERE, '..', '..'))      # .../f1tenth_ws/src
LAB5 = os.path.join(SRC, 'ese-6150-lab-5-pure-pursuit-group-12')
LAB7 = os.path.join(SRC, 'ese-6150-lab-7-model-predictive-control-group-12')
# RACE3 = os.path.join()


# Wall segments that close off everything that branches off the loop, as polylines in the
# map frame [m]. Each one sits on the extension of the hallway wall it replaces, shifted out
# by half the drawn thickness so its inner edge is flush with the real wall (wall lines were
# fitted to the map; fit error 2-5 cm). Corner ones meet where the two outer walls cross.
# Made for particle_filter/maps/levine_2nd.yaml (origin [-23.692, -0.820]); if that map is
# re-made, check these with the plot.
LEVINE_BLOCK_SEGMENTS = {
    # top-left corner: the left hallway keeps going north. Top hallway's north wall, extended
    # west past the left hallway's west wall.
    'top-left north hallway': [(-10.83, 26.30), (-12.50, 27.07)],
    # top-left inside corner: gap into the pocket between the two lines of the inner wall
    'top-left inner wall pocket': [(-11.57, 24.29), (-11.29, 24.92)],
    # left hallway, around y = 21-22: open area to the west, alcove to the east
    'left west opening': [(-14.95, 20.80), (-14.07, 22.78)],
    'left east alcove': [(-13.40, 20.26), (-12.59, 22.04)],
    # bottom-left corner: the left hallway keeps going south-west. Bottom hallway's south
    # wall, extended west past the left hallway's west wall.
    'bottom-left south-west hallway': [(-14.93, 16.36), (-16.87, 17.22)],
    # bottom hallway, x ~ 0: gap in the south wall
    'bottom-middle gap': [(-0.95, 10.18), (0.53, 9.53)],
    # bottom-right corner: hallways keep going south and east. Bottom hallway's south wall
    # to the outer corner, then the right hallway's east wall from there.
    'bottom-right south + east hallways': [(4.37, 7.83), (5.94, 7.13), (7.16, 9.87)],
}

# Per track: map yaml, default seed CSV, wall segments to draw. Segments are in that map's
# frame, so never reuse one track's segments on another map.
TRACKS = {
    'levine_2nd': dict(
        map=os.path.join(SRC, 'particle_filter', 'maps', 'levine_2nd.yaml'),
        seed=os.path.join(LAB7, 'mpc', 'tools', 'levine_real_clicks.csv'),
        block_segments=LEVINE_BLOCK_SEGMENTS),
    # Lab 5 race track: one closed loop around an inner island, no side openings. The image
    # is race1.pgm shifted 3 px (0.15 m) in +x with the same origin; its right wall at
    # y ~ 1.3-4.0 fell off the image edge, which still counts as wall here (not free).
    'race1_cleaned': dict(
        map=os.path.join(SRC, 'particle_filter', 'maps', 'race1_cleaned_fixed.yaml'),
        seed=os.path.join(LAB5, 'pure_pursuit', 'waypoints', 'race1.csv'),
        block_segments={}),
    # race2 (2026-11-03): like race1 in a different frame, one closed loop around an inner
    # island, no openings (checked: the free space is one closed region). Seed = race1's
    # centerline moved onto this map by matching the walls (rotation 13.6 deg).
    'race2': dict(
        map=os.path.join(SRC, 'particle_filter', 'maps', 'race2_remapped_edited.yaml'),
        seed=os.path.join(HERE, 'race2_seed.csv'),
        block_segments={}),
    # Any other map whose track is already one closed loop (nothing to close off), e.g. a seed
    # from make_seed_from_map.py: give --map, --seed and --name. Raceline Studio uses this.
    'custom': dict(map=None, seed=None, block_segments={}),
}
BLOCK_WIDTH_PX = 4          # thickness of the drawn walls (4 px = 0.2 m at 0.05 m/px)
# Isolated blobs of non-free pixels this small (8-connected, not touching a wall) are scan
# noise inside the hallways. They are cleared in the blocked copy, otherwise a sideways ray
# stops on them and reports a ~0 m width. 16 px = 0.04 m^2 at 0.05 m/px.
SPECK_MAX_PX = 16


def _rel(path):
    """path relative to the workspace src/ for the file headers ('/' separators); the
    absolute path when that isn't possible (another drive on Windows)."""
    try:
        rel = os.path.relpath(path, SRC).replace(os.sep, '/')
        if not rel.startswith('../'):
            return rel
    except ValueError:
        pass
    path = os.path.abspath(path)
    home = os.path.expanduser('~')
    if path.startswith(home + os.sep):
        path = '~' + path[len(home):]
    return path.replace(os.sep, '/')


# ---------------------------------------------------------------- map
class GridMap:
    """ROS map (yaml + image) with a boolean free mask. Unknown pixels count as wall."""

    def __init__(self, yaml_path):
        with open(yaml_path) as f:
            self.meta = yaml.safe_load(f)
        self.yaml_path = yaml_path
        self.img = np.array(Image.open(os.path.join(os.path.dirname(yaml_path),
                                                    self.meta['image'])).convert('L'))
        self.res = float(self.meta['resolution'])
        self.ox, self.oy = (float(v) for v in self.meta['origin'][:2])
        self.h, self.w = self.img.shape
        self._update_free()

    def _update_free(self):
        g = self.img.astype(float) / 255.0
        p_occ = g if self.meta.get('negate', 0) else 1.0 - g
        self.free = p_occ < self.meta['free_thresh']          # same rule as track_map.py
        self.dist = distance_transform_edt(self.free) * self.res

    def to_pixel(self, xy):
        """World -> continuous (col, row), pixel centres at integers (matches track_map.py)."""
        xy = np.asarray(xy, dtype=float)
        col = (xy[..., 0] - self.ox) / self.res - 0.5
        row = (self.h - 0.5) - (xy[..., 1] - self.oy) / self.res
        return col, row

    def is_free(self, xy):
        col, row = self.to_pixel(xy)
        c, r = np.rint(col).astype(int), np.rint(row).astype(int)
        inside = (c >= 0) & (c < self.w) & (r >= 0) & (r < self.h)
        out = np.zeros(c.shape, dtype=bool)
        out[inside] = self.free[r[inside], c[inside]]
        return out

    def clearance(self, xy):
        """Distance [m] to the nearest non-free pixel (nearest-pixel lookup)."""
        col, row = self.to_pixel(xy)
        c = np.clip(np.rint(col).astype(int), 0, self.w - 1)
        r = np.clip(np.rint(row).astype(int), 0, self.h - 1)
        return self.dist[r, c]

    def draw_walls(self, segments, width_px):
        """Burn polylines (world coords) into the image as occupied (black) pixels."""
        im = Image.fromarray(self.img)
        d = ImageDraw.Draw(im)
        for pts in segments.values():
            col, row = self.to_pixel(np.array(pts))
            xy = list(zip(col.tolist(), row.tolist()))
            d.line(xy, fill=0, width=width_px, joint='curve')
            for x, y in xy:                         # round ends so joints have no gaps
                rr = width_px / 2.0
                d.ellipse([x - rr, y - rr, x + rr, y + rr], fill=0)
        self.img = np.array(im)
        self._update_free()

    def remove_specks(self, max_px):
        """Mark small isolated non-free blobs as free. Returns their centres (world, (K, 2))."""
        lab, n = label(~self.free, structure=np.ones((3, 3)))
        sizes = np.bincount(lab.ravel())
        small = np.flatnonzero(sizes <= max_px)
        small = small[small != 0]
        mask = np.isin(lab, small)
        self.img[mask] = 254
        self._update_free()
        centres = []
        for k in small:
            r, c = np.nonzero(lab == k)
            centres.append([self.ox + (c.mean() + 0.5) * self.res,
                            self.oy + (self.h - 0.5 - r.mean()) * self.res])
        return np.array(centres).reshape(-1, 2)

    def save(self, yaml_out):
        stem = os.path.splitext(os.path.basename(yaml_out))[0]
        Image.fromarray(self.img).save(os.path.join(os.path.dirname(yaml_out), stem + '.pgm'))
        meta = dict(self.meta, image=stem + '.pgm')
        with open(yaml_out, 'w') as f:
            f.write(f'# {stem}: copy of {_rel(self.yaml_path)} with the side\n'
                    '# openings closed off and small noise specks cleared by make_centerline.py.\n'
                    '# For min_curv_raceline only: the particle filter keeps using the full map.\n')
            yaml.safe_dump(meta, f, default_flow_style=None, sort_keys=False)

    def extent(self):
        return [self.ox, self.ox + self.w * self.res, self.oy, self.oy + self.h * self.res]


def ray_lengths(gmap, origins, dirs, cap, step):
    """Distance along each ray to the first non-free pixel, at most cap."""
    t = np.arange(step, cap + step / 2.0, step)
    pts = origins[:, None, :] + t[None, :, None] * dirs[:, None, :]       # (N, K, 2)
    blocked = ~gmap.is_free(pts)
    hit = blocked.any(axis=1)
    first = np.argmax(blocked, axis=1)
    # the wall surface lies between the last free sample and the first blocked one
    return np.where(hit, t[first] - step / 2.0, cap), hit


# ---------------------------------------------------------------- geometry
def resample_closed(xy, ds, smooth_sigma=0.0, start=None):
    """Closed periodic spline through xy, resampled every ~ds m.

    Returns points (N, 2), left unit normals (N, 2), spacing. The first point is the spline
    point nearest `start` (default: xy[0]).
    """
    if np.linalg.norm(xy[0] - xy[-1]) < 1e-9:
        xy = xy[:-1]
    closed = np.vstack([xy, xy[:1]])
    tck, _ = splprep([closed[:, 0], closed[:, 1]], s=len(xy) * smooth_sigma ** 2, per=1)
    u = np.linspace(0.0, 1.0, 50 * len(xy) + 1)
    x, y = splev(u, tck)
    s = np.concatenate([[0.0], np.cumsum(np.hypot(np.diff(x), np.diff(y)))])
    length = s[-1]
    # shift the parameter so the loop starts nearest `start`
    start = xy[0] if start is None else np.asarray(start, dtype=float)
    k0 = int(np.argmin(np.hypot(x - start[0], y - start[1])))
    n = max(int(round(length / ds)), 8)
    s_new = (s[k0] + np.arange(n) * length / n) % length
    u_new = np.interp(s_new, s, u)
    p = np.column_stack(splev(u_new, tck))
    d = np.column_stack(splev(u_new, tck, der=1))
    d /= np.linalg.norm(d, axis=1, keepdims=True)
    normals = np.column_stack([-d[:, 1], d[:, 0]])
    return p, normals, length / n


def signed_area(xy):
    return 0.5 * float(np.sum(xy[:, 0] * np.roll(xy[:, 1], -1) - np.roll(xy[:, 0], -1) * xy[:, 1]))


def curve_distance(p, curve):
    """Largest distance from the points p to the closed polyline `curve` (densified)."""
    q = np.vstack([curve, curve[:1]])
    t = np.linspace(0.0, 1.0, 10, endpoint=False)
    dense = (q[:-1, None] * (1 - t[None, :, None]) + q[1:, None] * t[None, :, None]).reshape(-1, 2)
    return float(cKDTree(dense).query(p)[0].max())


def centering_shift(wl, wr, open_margin):
    """How far to move each point along its left normal (+ = left) to centre it.

    Normally halfway between the walls. Where one side reads much wider than the usual
    hallway width (a corner, where that ray runs diagonally into the outer corner, or an
    opening), that side is ignored and the point is kept half a hallway width from the
    near wall instead. Without this the line bulges toward the outside of every corner.
    """
    total = wl + wr
    width = float(np.median(total))
    shift = 0.5 * (wl - wr)
    wide = total > width + open_margin
    left_open = wide & (wl > wr)
    right_open = wide & (wr >= wl)
    shift[left_open] = 0.5 * width - wr[left_open]
    shift[right_open] = wl[right_open] - 0.5 * width
    return shift, int(np.sum(wide))


def recenter(gmap, seed, ds, cap, tol, max_iters, relax, smooth_pts, start, open_margin):
    """Move the points to the middle of the hallway until the curve stops moving.

    Convergence is measured on the curve (largest distance from the new points to the
    previous curve), not on each point's wanted move: the walls are pixel-rough, so the
    wanted moves never all drop to zero, but the smoothed curve settles.
    """
    p, n, _ = resample_closed(seed, ds, start=start)
    print(f'{"iter":>4} {"points":>6} {"curve moved [m]":>16} {"rms move [m]":>13} {"one-sided":>10}')
    for it in range(1, max_iters + 1):
        wl, hit_l = ray_lengths(gmap, p, n, cap, gmap.res / 4)
        wr, hit_r = ray_lengths(gmap, p, -n, cap, gmap.res / 4)
        shift, n_wide = centering_shift(wl, wr, open_margin)       # + = move left
        shift = gaussian_filter1d(shift, smooth_pts, mode='wrap') if smooth_pts > 0 else shift
        move = relax * shift
        prev = p
        # refit + resample (keeps spacing even and smooths a little)
        p, n, _ = resample_closed(p + move[:, None] * n, ds, smooth_sigma=0.01, start=start)
        moved = curve_distance(p, prev)
        rms = float(np.sqrt(np.mean(move ** 2)))
        print(f'{it:>4} {len(p):>6} {moved:>16.4f} {rms:>13.4f} '
              f'{n_wide:>10}')
        if moved < tol:
            print(f'converged after {it} iterations')
            break
    else:
        print(f'!! stopped at max_iters={max_iters}, curve still moved {moved:.3f} m > tol {tol} m')
    return p


# ---------------------------------------------------------------- output
def write_csv(path, p, wr, wl, info):
    header = ('x_m, y_m, w_tr_right_m, w_tr_left_m\n'
              + info)
    np.savetxt(path, np.column_stack([p, wr, wl]), delimiter=', ', fmt='%.4f',
               header=header, comments='# ')


def plot(png, name, gmap, seed, p, n, wr, wl, cap, segments, specks=None):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    s = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(p, axis=0), axis=1))])
    fig = plt.figure(figsize=(16, 13))
    ax = fig.add_axes([0.05, 0.30, 0.9, 0.67])
    ax.imshow(gmap.img, cmap='gray', extent=gmap.extent(), interpolation='nearest')
    for name, pts in segments.items():
        pts = np.array(pts)
        ax.plot(pts[:, 0], pts[:, 1], 'r-', lw=2.5,
                label='added walls (blocked map)' if name == next(iter(segments)) else None)
    if specks is not None and len(specks):
        ax.plot(specks[:, 0], specks[:, 1], 'x', color='tab:red', ms=6, mew=1.2,
                label='noise specks cleared')
    loop = lambda a: np.vstack([a, a[:1]])                       # noqa: E731
    ax.plot(*loop(seed).T, ':', color='tab:orange', lw=1, label='seed path')
    ax.plot(*loop(p + wl[:, None] * n).T, '-', color='tab:green', lw=0.8, label='left edge (w_left)')
    ax.plot(*loop(p - wr[:, None] * n).T, '-', color='tab:purple', lw=0.8, label='right edge (w_right)')
    ax.plot(*loop(p).T, 'b-', lw=1.5, label='centerline')
    ax.plot(*p[0], 'r*', ms=16, label='first point (start/finish)')
    for i in range(0, len(p), max(len(p) // 12, 1)):
        j = (i + 3) % len(p)
        ax.annotate('', xy=p[j], xytext=p[i], arrowprops=dict(color='b', width=1.5, headwidth=8))
    pad = 1.5
    ax.set_xlim(p[:, 0].min() - pad, p[:, 0].max() + pad)
    ax.set_ylim(p[:, 1].min() - pad, p[:, 1].max() + pad)
    ax.set_aspect('equal')
    ax.grid(alpha=0.3)
    ax.legend(loc='lower left', fontsize=9)
    ax.set_title(f'{name} centerline: {len(p)} points, {s[-1] + np.linalg.norm(p[0] - p[-1]):.2f} m, '
                 'counter-clockwise (arrows = driving direction)')
    ax.set_xlabel('x [m]')
    ax.set_ylabel('y [m]')

    a2 = fig.add_axes([0.07, 0.05, 0.86, 0.19])
    a2.plot(s, wl, color='tab:green', label='w_left')
    a2.plot(s, wr, color='tab:purple', label='w_right')
    a2.plot(s, wl + wr, 'k-', lw=0.8, label='total width')
    a2.axhline(cap, color='r', ls='--', lw=0.8, label=f'cap {cap} m')
    a2.set_xlabel('s along centerline [m]')
    a2.set_ylabel('[m]')
    a2.grid(alpha=0.3)
    a2.legend(loc='upper right', ncol=4, fontsize=9)
    a2.set_title('widths (a spike in total width = a gap in the walls)')
    fig.savefig(png, dpi=90)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--track', default=TRACK, choices=sorted(TRACKS),
                    help=f'which entry of TRACKS to build (default: TRACK = {TRACK})')
    ap.add_argument('--map', help="map yaml to block and measure on (default: the track's)")
    ap.add_argument('--seed', help='CSV whose first two columns are a driven loop (x, y) '
                                   "(default: the track's)")
    ap.add_argument('--out-dir', default=HERE, help='where the CSV, blocked map and plot go')
    ap.add_argument('--name', help='output prefix (default: the track name)')
    ap.add_argument('--ds', type=float, default=0.2, help='point spacing while re-centering [m]')
    ap.add_argument('--ds-out', type=float, default=0.1, help='point spacing of the CSV [m]')
    ap.add_argument('--cap', type=float, default=1.5, help='max wall distance per side [m]')
    ap.add_argument('--tol', type=float, default=0.01, help='stop when the curve moves less than this [m]')
    ap.add_argument('--max-iters', type=int, default=50)
    ap.add_argument('--relax', type=float, default=0.7, help='fraction of each move applied')
    ap.add_argument('--smooth', type=float, default=3.0,
                    help='Gaussian smoothing of the moves, in points of --ds (3 x 0.2 m = 0.6 m; '
                         'lower is noisier and may not converge)')
    ap.add_argument('--open-margin', type=float, default=0.25,
                    help='a point whose total width is this much above the median is at a corner '
                         'or opening: centre it on the near wall only [m]')
    ap.add_argument('--start', type=float, nargs=2, metavar=('X', 'Y'), default=None,
                    help='put the first point (start/finish) nearest this spot '
                         '(default: the seed\'s first point)')
    args = ap.parse_args()
    trk = TRACKS[args.track]
    args.map = args.map or trk['map']
    args.seed = args.seed or trk['seed']
    if not args.map or not args.seed:
        ap.error(f'--track {args.track} needs --map and --seed')
    args.name = args.name or args.track
    segments = trk['block_segments']
    print(f'track: {args.track}')

    os.makedirs(args.out_dir, exist_ok=True)
    blocked_yaml = os.path.join(args.out_dir, f'{args.name}_blocked.yaml')
    csv_path = os.path.join(args.out_dir, f'{args.name}_centerline.csv')
    png_path = os.path.join(args.out_dir, f'{args.name}_centerline.png')

    # 1. blocked map
    gmap = GridMap(os.path.abspath(args.map))
    specks = gmap.remove_specks(SPECK_MAX_PX)     # before drawing, so new walls stay intact
    gmap.draw_walls(segments, BLOCK_WIDTH_PX)
    gmap.save(blocked_yaml)
    print(f'map:  {args.map}\n  -> {blocked_yaml} ({len(segments)} openings closed, '
          f'{len(specks)} noise specks <= {SPECK_MAX_PX} px cleared)')

    # 2. seed, counter-clockwise
    seed = np.loadtxt(args.seed, delimiter=',', comments='#')[:, :2]
    if signed_area(seed) < 0:
        print('seed is clockwise: reversing it')
        seed = seed[::-1]
    start = seed[0] if args.start is None else np.array(args.start)
    print(f'seed: {args.seed} ({len(seed)} points)')

    # 3. re-center
    p = recenter(gmap, seed, args.ds, args.cap, args.tol, args.max_iters, args.relax,
                 args.smooth, start, args.open_margin)

    # 4. final resample + widths
    p, n, ds_act = resample_closed(p, args.ds_out, smooth_sigma=0.0, start=start)
    wl, hit_l = ray_lengths(gmap, p, n, args.cap, gmap.res / 4)
    wr, hit_r = ray_lengths(gmap, p, -n, args.cap, gmap.res / 4)
    if signed_area(p) <= 0:
        raise SystemExit('!! result is not counter-clockwise: check the seed')
    if not np.all(gmap.is_free(p)):
        raise SystemExit('!! some centerline points are inside a wall: check the track\'s block_segments')
    length = len(p) * ds_act
    clear = gmap.clearance(p)
    width = wl + wr
    print(f'centerline: {len(p)} points every {ds_act:.3f} m, {length:.2f} m, counter-clockwise')
    print(f'  width   min {width.min():.2f}  median {np.median(width):.2f}  max {width.max():.2f} m')
    print(f'  offset from middle (|w_left - w_right| / 2): max {np.max(np.abs(wl - wr)) / 2:.3f} m')
    print(f'  nearest wall in any direction: {clear.min():.2f} m')
    print(f'  rays that hit the {args.cap} m cap: left {int(np.sum(~hit_l))}, right {int(np.sum(~hit_r))}')

    info = (f'{args.name} centerline, {len(p)} points every {ds_act:.3f} m, {length:.2f} m, '
            f'counter-clockwise, first point = start/finish. make_centerline.py: '
            f'map {_rel(os.path.abspath(args.map))} '
            f'{"with side openings closed" if segments else "with noise specks cleared"} '
            f'({os.path.basename(blocked_yaml)}), seed {os.path.basename(args.seed)}, '
            f'widths capped at {args.cap} m')
    write_csv(csv_path, p, wr, wl, info)
    near = specks[np.min(np.linalg.norm(specks[:, None] - p[None], axis=2), axis=1) < 1.0] \
        if len(specks) else specks
    print(f'  specks cleared within 1 m of the centerline: {len(near)} (x marks in the plot)')
    wide = np.flatnonzero(width > 1.8)
    if len(wide):
        print(f'  wider than 1.8 m at {len(wide)} points, e.g. ' + ', '.join(
            f'({p[i, 0]:.1f}, {p[i, 1]:.1f})' for i in wide[::max(len(wide) // 6, 1)]))
    plot(png_path, args.name, gmap, seed, p, n, wr, wl, args.cap, segments, near)
    print(f'wrote {csv_path}\nwrote {png_path}')


if __name__ == '__main__':
    main()
