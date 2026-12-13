# Raceline Studio for min_curv_raceline: status (2026-12-13, paused)

Goal: a web UI for `python3 -m min_curv_raceline.min_curv_raceline`, in the style of
`raceline_UI_f1tenth` (Raceline Studio).

https://github.com/cedrichld/raceline_UI_f1tenth.git

The version before any of this is in `~/roboracer_ws/src/min_curv_raceline` on the Jetson
(full copy incl. .git and untracked files).

## Done and tested
- `min_curv_raceline/min_curv_raceline.py` refactored into `generate()`, `info_line()`,
  `write_outputs()`, `plot()`; `main()` uses them. Regression: the race-day params
  (`params_race3_final_s36_m40_mu32_v54_b20.yaml`) give byte-identical CSVs and identical
  console output, old vs new code.
- `min_curv_raceline/studio.py`: server on Python's `http.server` (no Flask needed).
  Run: `cd <repo> && python3 -m min_curv_raceline.studio` -> http://localhost:5051
  (`--port`, `--host 0.0.0.0`, `--no-browser`, `--mppi-waypoints DIR`).
  The optimizer runs in a subprocess (about 54 s per run on the Jetson), log streamed, Cancel = terminate.
  Tested through the API on a scratch copy of the repo: presets, map PNG, centerline,
  raceline loading (9-col MPPI, 7-col TUM, mintime csv), path traversal refused, one run at a
  time, full run (lap 20.29 s, same iterations + repair as CLI), save with exists check /
  bad name refused / new name written. The saved MPPI csv data rows == race-day csv.

## Not verified yet
- `min_curv_raceline/studio_static/index.html` + `app.js` (+ Chart.js copied from
  raceline_UI_f1tenth). A headless Firefox screenshot shows the layout renders, but it was
  taken before the data loaded, so the in-browser behaviour is untested:
  presets list, selects, map drawing, speed-coloured line, slots, charts, hover, save dialog.
  First step next time: open the page, check the browser console for JS errors.

## Ideas not done
- Centerline creation (make_seed_from_map.py / make_centerline.py) from the UI.
- README section for the studio; setup.py package_data + console script for a colcon install
  (the package is COLCON_IGNOREd and run from source, so not needed for that).

## Moving to another machine
Only 40 files are tracked in git. Untracked: `make_centerline/` (maps + centerlines), all
race3 params yamls in `config/`, most of `racelines/`, `COLCON_IGNORE`, and the new studio
files. Presets hold absolute `/home/nvidia/...` paths; the studio maps them to `~/...`, so
the same folder layout under the new home works.
