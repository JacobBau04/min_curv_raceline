"""Seed for make_centerline.py from the map alone (no driven lap): the cheapest closed loop
around the track's inner structure, where a cell's cost falls with its distance to the
nearest wall (capped, so wide areas don't pull the loop into pockets).

How: block a 1-pixel cut across the lane from the inner structure to the outer wall, then
Dijkstra from just one side of the cut to just the other side. The only way round is the
whole lap. Start on the right of the cut = moving +x along the bottom lane = counter-clockwise.

usage: python3 make_seed_from_map.py MAP.yaml OUT.csv [--cut-x X] [--cap M] [--plot PNG]
"""
import argparse
from pathlib import Path

import numpy as np
import yaml
from PIL import Image
from scipy.ndimage import distance_transform_edt, label
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import dijkstra

ap = argparse.ArgumentParser()
ap.add_argument('map_yaml')
ap.add_argument('out_csv')
ap.add_argument('--cut-x', type=float, default=None, help='x [m] of the cut (default: middle of the inner structure)')
ap.add_argument('--cap', type=float, default=1.0, help='clearance above this costs the same [m]')
ap.add_argument('--power', type=float, default=2.0)
ap.add_argument('--ds', type=float, default=0.2, help='seed point spacing [m]')
ap.add_argument('--plot', default=None)
a = ap.parse_args()

m = yaml.safe_load(Path(a.map_yaml).read_text())
img_path = Path(m['image']) if Path(m['image']).is_absolute() else Path(a.map_yaml).parent / m['image']
img = np.flipud(np.array(Image.open(img_path).convert('L')))      # row 0 = lowest y
res, ox, oy = float(m['resolution']), float(m['origin'][0]), float(m['origin'][1])
free = img >= 250                                    # unknown (205) and occupied = wall
H, W = free.shape

# inner structure = the non-free component that doesn't touch the image border
lab, n = label(~free, structure=np.ones((3, 3)))
border = set(np.unique(np.r_[lab[0], lab[-1], lab[:, 0], lab[:, -1]]))
inner = [i for i in range(1, n + 1) if i not in border]
sizes = {i: int(np.sum(lab == i)) for i in inner}
island_id = max(sizes, key=sizes.get)
island = lab == island_id
print(f'inner structures: {len(inner)} (using the largest, {sizes[island_id]} px)')

# cut: a column from the island's lowest pixel down to the outer wall (through the bottom lane)
cols = np.where(island.any(axis=0))[0]
c = int(round((a.cut_x - ox) / res)) if a.cut_x is not None else int(np.median(cols))
r_isl = int(np.where(island[:, c])[0].min())
r = r_isl - 1
while r >= 0 and free[r, c]:
    r -= 1
r_wall = r
cut = np.zeros_like(free)
cut[r_wall + 1:r_isl, c] = True
print(f'cut at x = {ox + (c + 0.5) * res:.2f} m, from y = {oy + (r_wall + 1.5) * res:.2f} '
      f'to {oy + (r_isl - 0.5) * res:.2f} m')

clear = distance_transform_edt(free) * res
cost_cell = 1.0 / np.maximum(np.minimum(clear, a.cap), res) ** a.power
ok = free & ~cut
idx = -np.ones(free.shape, int)
idx[ok] = np.arange(ok.sum())
rows, cols_, data = [], [], []
for dr, dc in ((0, 1), (1, 0), (1, 1), (1, -1)):
    r0, r1 = max(0, -dr), H - max(0, dr)
    c0, c1 = max(0, -dc), W - max(0, dc)
    A = ok[r0:r1, c0:c1] & ok[r0 + dr:r1 + dr, c0 + dc:c1 + dc]
    i = idx[r0:r1, c0:c1][A]
    j = idx[r0 + dr:r1 + dr, c0 + dc:c1 + dc][A]
    step = res * np.hypot(dr, dc)
    w = step * 0.5 * (cost_cell[r0:r1, c0:c1][A] + cost_cell[r0 + dr:r1 + dr, c0 + dc:c1 + dc][A])
    rows += [i, j]; cols_ += [j, i]; data += [w, w]
G = coo_matrix((np.concatenate(data), (np.concatenate(rows), np.concatenate(cols_))),
               shape=(ok.sum(),) * 2).tocsr()

# start/end: the most open cell next to the cut on each side
lane = np.arange(r_wall + 1, r_isl)
rs = lane[np.argmax(clear[lane, c + 1])]
re_ = lane[np.argmax(clear[lane, c - 1])]
s, e = idx[rs, c + 1], idx[re_, c - 1]
dist, pred = dijkstra(G, directed=False, indices=s, return_predecessors=True)
if not np.isfinite(dist[e]):
    raise SystemExit('no loop found around the inner structure')
path = [e]
while path[-1] != s:
    path.append(pred[path[-1]])
path = path[::-1]
rr, cc = np.divmod(np.flatnonzero(ok)[path], W)
xy = np.column_stack([ox + (cc + 0.5) * res, oy + (rr + 0.5) * res])

# resample every ds along the path
seg = np.hypot(*np.diff(xy, axis=0).T)
s_along = np.r_[0, np.cumsum(seg)]
keep = np.searchsorted(s_along, np.arange(0, s_along[-1], a.ds))
seed = xy[keep]
area = 0.5 * np.sum(seed[:, 0] * np.roll(seed[:, 1], -1) - np.roll(seed[:, 0], -1) * seed[:, 1])
cl = clear[rr, cc]
print(f'loop: {s_along[-1]:.1f} m, {len(seed)} points every {a.ds} m, '
      f'{"counter-clockwise" if area > 0 else "CLOCKWISE"}, wall clearance min {cl.min():.2f} m, '
      f'median {np.median(cl):.2f} m')
hdr = (f'x, y  seed made from {Path(a.map_yaml).name} by make_seed_from_map.py (no driven lap): '
       f'cheapest loop around the inner structure, clearance cap {a.cap} m, '
       f'{"counter-clockwise" if area > 0 else "clockwise"}, start = right of the cut at x = '
       f'{ox + (c + 0.5) * res:.2f} m')
np.savetxt(a.out_csv, seed, fmt='%.4f', delimiter=',', header=hdr)
print(f'wrote {a.out_csv}')

if a.plot:
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(15, 6.5))
    ax.imshow(np.where(free, 1.0, np.where(img < 100, 0.0, 0.75)), cmap='gray', origin='lower',
              extent=[ox, ox + W * res, oy, oy + H * res], vmin=0, vmax=1)
    ax.plot(seed[:, 0], seed[:, 1], '-', color='C0', lw=1.5, label='seed')
    ax.plot(*seed[0], 'o', color='C2', ms=8, label='start')
    k = len(seed) // 12
    for i in range(k, len(seed) - 1, k):
        d = seed[i + 1] - seed[i]
        ax.annotate('', xy=seed[i] + d * 3, xytext=seed[i], arrowprops=dict(arrowstyle='->', color='C3', lw=1.5))
    ax.plot([ox + (c + 0.5) * res] * 2, [oy + (r_wall + 1) * res, oy + r_isl * res], 'r--', lw=1, label='cut')
    ax.set_aspect('equal'); ax.legend(loc='upper right'); ax.set_xlabel('x [m]'); ax.set_ylabel('y [m]')
    ax.set_title('race3 seed (arrows = driving direction)')
    fig.tight_layout(); fig.savefig(a.plot, dpi=100)
    print(f'wrote {a.plot}')
