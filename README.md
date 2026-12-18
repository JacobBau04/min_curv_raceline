# min_curv_raceline

Minimum-curvature raceline and speed-profile generator for a 1/10-scale RoboRacer (F1TENTH) car, with **Raceline Studio**,
a browser UI for it. It made the racelines our car drove in race 3 of Penn ESE 6150; the best lap, 19.84 s on the 66 m
track, was on `race3_final_s36_m40_mu32_v52_b20`.

![Raceline Studio](docs/studio.png)

## What it does

1. **Centerline.** Reads a closed centerline `x, y, w_right, w_left` (made from the map by the scripts in
   [`make_centerline/`](make_centerline/), or from the UI), smooths it and resamples it every `ds_opt` metres.
2. **Bounds.** Each point may move along its normal by an offset `alpha`. With a map, the bounds come from the map's
   distance field (walls in every direction, not only sideways), keeping half the car width plus `safety_margin` from
   every wall.
3. **Path (QP).** With the tangent frozen, curvature is linear in the offsets, `kappa = c + G alpha`. Each iteration
   solves `min ||c + G alpha||^2` subject to the bounds and the steering limit `|kappa| <= tan(max_steer) / wheelbase`
   (cvxpy + OSQP), until `alpha` stops changing. The finished spline is checked against the map at every output point;
   where it comes too close to a wall, the bounds are tightened and the QP solved again.
4. **Speed.** Cornering cap `sqrt(mu g / |kappa|)`, then a forward pass (acceleration limit, friction circle) and a
   backward pass (braking limit), capped at `v_max`. Gives the speed, the acceleration and the predicted lap time.

## Install

Python 3 (tested with 3.12, on Ubuntu and Windows); no ROS needed:

```bash
git clone https://github.com/JacobBau04/min_curv_raceline.git ~/f1tenth_ws/src/min_curv_raceline
cd ~/f1tenth_ws/src/min_curv_raceline
pip install -r requirements.txt
```

Clone it to `~/f1tenth_ws/src/min_curv_raceline` (also on Windows: `C:\Users\<you>\f1tenth_ws\src\...`). The presets in
`config/` were written on the car with absolute `/home/nvidia/...` paths; on a machine without that user they are read
as the same path under your home folder, so they work unchanged with that layout.

## Raceline Studio (web UI)

```bash
cd ~/f1tenth_ws/src/min_curv_raceline
python3 -m min_curv_raceline.studio            # opens http://localhost:5051
```

It opens on the race-3 track, `race3_final`, with the race-day preset `race3_final_s36_m40_mu32_v54_b20`.

Options: `--preset NAME` (open another `config/` preset), `--port`, `--no-browser`, `--host 0.0.0.0` (reachable from
other machines), `--mppi-waypoints DIR` (the race code's waypoints folder, browsed and used as the copy target),
`--maps-dir DIR` (more maps for "new from a map").

- **Presets** (left): a `config/` params file fills the form. Presets whose centerline or map is not on this machine are
  greyed out.
- **Parameters** (right): vehicle, limits, discretization, optimizer, with the derived limits (lateral acceleration,
  minimum radius, kept distance from walls) and a suggested file name.
- **Run optimizer**: runs in its own process (about 30 s on a laptop, 55 s on the Jetson). The log streams into the
  Log tab; Cancel stops it.
- **Map**: the line coloured by speed, the centerline, the band the car centre must stay in, and the start and
  direction. Hover for speed, curvature, acceleration and wall distance at any point. Drag to pan, scroll to zoom,
  double-click to fit.
- **Charts**: speed and acceleration, curvature against the steering limit, offset against its bounds, wall clearance.
- **Compare**: click saved racelines to overlay them (MPPI 9-column, TUM 7-column, or 4-column MPC / pure-pursuit
  CSVs). A saved file can load the preset that made it.
- **Save** a run: writes the same files as the command line, under a name you choose, and can copy the MPPI CSV into
  the race code's waypoints folder. Existing files are only overwritten after you confirm.
- **New centerline from a map** (next to the centerline list): pick a ROS map `.yaml`, a name and optionally the
  start point (click it on the map). It runs `make_seed_from_map.py` and `make_centerline.py` and selects the result.
  This works for tracks that are one closed loop around one inner wall. A map with side hallways first needs them
  closed off with block segments in `make_centerline.py`.

## Command line

```bash
cd ~/f1tenth_ws/src/min_curv_raceline
python3 -m min_curv_raceline.min_curv_raceline --params config/params_race3_final_s36_m40_mu32_v54_b20.yaml --no-plot
```

`--track`, `--out-dir`, `--waypoints-dir` and `--name` override the YAML. Every file the studio saves can be made again
this way from its saved `config/params_<name>.yaml`.

Centerline from a map without the UI:

```bash
cd make_centerline
python3 make_seed_from_map.py MAP.yaml NAME_seed.csv
python3 make_centerline.py --track custom --map MAP.yaml --seed NAME_seed.csv --name NAME
```

## Files

| File | Contents |
|---|---|
| `config/params_<name>.yaml` | one preset: centerline, map, vehicle, limits, discretization, optimizer |
| `racelines/<name>.csv` | RoboRacer MPPI format: `s; x; y; psi; kappa; vx; ax; w_right; w_left`, 3 header lines |
| `racelines/full_racelines/<name>_raceline.csv` | TUM style: `s; x; y; psi; kappa; vx; ax` |
| `racelines/<name>_raceline.png` | overview plot |
| `make_centerline/<track>_centerline.csv` | centerline `x, y, w_right, w_left`, counter-clockwise |
| `make_centerline/<track>_blocked.yaml/.pgm` | map copy with side openings closed and noise specks removed (bounds only) |

Every raceline CSV carries a header line with the settings that made it and its predicted lap time; every centerline
CSV, the map and seed it came from.

Names encode the settings: `race3_final_s36_m40_mu32_v54_b20` = track `race3_final`, max steering 0.36 rad, 0.40 m
safety margin, friction 0.32, top speed 5.4 m/s, braking 2.0 m/s².

## Credits

Penn ESE 6150 (F1TENTH / RoboRacer), Group 12, fall 2026. The UI follows the layout of the team's Raceline Studio
([raceline_UI_f1tenth](https://github.com/cedrichld/raceline_UI_f1tenth)).
