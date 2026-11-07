# Safe Skies

Trajectory Optimization for Collision-Free Multi-Drone Delivery. An optimization
course project by Amogh Gurudatta, Surya Kiran Basava, Varshini Praveen, and
Varshini Balaji.

Plan delivery flights using real Amazon depot/dropoff coordinates and
OpenStreetMap buildings. Compare independent convex trajectories with jointly
coordinated trajectories, verify feasibility, and visualize the results.

## Current status (7 November 2026)

- **Main example (`dla5-urban-n3`):** three real DLA5 destinations 1.09–1.64 km
  from the depot and 1,510 mapped buildings. Independent flights take off from
  separate nearby free-ground pads, follow fixed convex corridor chains around
  obstacles (or above sufficiently low roofs), and land at surface pads.
- **Easy problem (independent QPs):** all three solve to optimality (total control
  effort 89.1246 m²/s³) and pass continuous-time verification, but **violate the
  10 m separation** (minima 9.285 m, 1.946 m, 18.152 m).
- **Hard problem (coordinated SCP), done:** sequential convex programming with an
  inner-approximation separation linearization, slack, trust region and exact
  between-knot refinement, plus a staggered-launch search when shared corridors
  force a conflict. Result: **verified jointly feasible** (all pairs ≥ 10 m, drone 3
  launches 16 s later), J = 88.8259, **price of realism +0.025 %**.
- **Experiments:** fleet size, separation and horizon sweeps. The price of realism
  ranges from about 0 % to +14.8 % (D_safe = 20 m) and +5.3 % (300 s horizon).
  See [phase 4](docs/phase4-status.md).
- **Not implemented yet:** the course-method comparison for the easy problem
  (barrier + gradient/Newton), and N = 5.
- **Viewer:** a local browser editor supports right-click height editing,
  multiple selections, bulk changes and re-optimization, with a coordinated vs
  independent toggle and conflict markers. Of the 1,510 buildings,
  728 heights are recorded, 591 use levels × 3 m, and 191 remain editable
  assumptions (20 m initially).
- **Regression example:** the earlier two-drone overhead scenario is kept.
- **Checks (7 Nov 2026, Python 3.14):** 30 passing tests, Ruff and the Node viewer
  test; every number above and in `docs/` comes from the tracked data.

## Read first

- [Implementation plan](docs/implementation-plan.md): phases, decisions, acceptance checks, and visualization.
- [Coordinated flights (hard problem)](docs/phase4-status.md): SCP formulation, re-timing, results and experiments.
- [Corridor/editor results](docs/phase3-status.md): longer routes, surface endpoints, height editing and reproduction.
- [Independent solver results](docs/phase2-status.md): overhead regression scenario, formulation and verification.
- [Phase 1 results](docs/phase1-status.md): data inspection and the small proposed instance.
- [Master context](master.md): original handoff and working formulation.
- [Data policy](data/README.md): inputs, provenance, licensing and redistribution.

## Quick start

Requires Python 3.11 or newer (developed and tested on 3.14). The datasets are
tracked in Git, so no download is needed. From the repository root:

```bash
bash scripts/setup.sh             # creates .venv, installs, checks both solvers, lint
source .venv/bin/activate
python -m pytest -q                 # 30 tests, about 1 minute
python scripts/solve_corridors.py   # easy problem: independent QPs, ~15–20 s
python scripts/solve_coordinated.py # hard problem: SCP + verification, ~1.5 min
python scripts/run_experiments.py   # sweeps -> outputs/experiments/, ~5 min
python scripts/viewer.py            # interactive editor at http://127.0.0.1:8765
```

On Windows, create and activate a venv, run `python -m pip install -e '.[dev,viz]'`,
then `python scripts/check_environment.py`. The environment check solves a tiny
known QP with both OSQP and Clarabel and does not run the drone project. No paid
solver or API key is needed. `requirements-lock.txt` lists the exact versions
verified on 7 November 2026 (`pip install -r requirements-lock.txt` then
`pip install -e . --no-deps`); the ranges in `pyproject.toml` are the supported
bounds. Record installed versions when running experiments.

## Repository layout

```text
src/safe_skies/       data, osm, geometry (input) · planning (corridors, pads, heights) ·
                      solvers (per-drone QP) · scp (coordinated solve) ·
                      verification (exact checks) · experiments ·
                      viewer, visualization, preview · overhead (earlier regression scenario)
scripts/              Setup, data preparation and experiment entry points
configs/              Editable scenario assumptions: dla5-urban (main, 3 stops, 240 s),
                      dla5-overhead (2-stop overhead regression), dla5-corridors
                      (2-stop surface/corridor scenario, 150 s, used by the tests)
docs/                 Implementation plan, formulation and measured results
data/raw/             Merged Amazon routes and cached OSM responses (tracked)
data/processed/       Instances derived from the raw data (tracked)
outputs/              Run artifacts, plots and exports (ignored; regenerate with scripts)
tests/                Python tests and a Node viewer-UI test (also run by GitHub Actions CI)
requirements-lock.txt Exact dependency versions last verified
```

## Rebuilding the data from sources

Only needed to audit or refresh the inputs. The tracked files are the result of:

```bash
# 1. Amazon routes (training + evaluation) -> data/raw/amazon/merged_route_data.json.gz
python scripts/import_amazon.py path/to/route_data.json path/to/eval_route_data.json
# 2. Small DLA5 instance and its OSM area (add --download to fetch from Overpass)
python scripts/prepare_instance.py --download
# 3. Expanded OSM area and the three-stop main instance
python scripts/fetch_osm.py --bbox 33.932 -117.307 33.952 -117.282 \
  --output data/raw/osm/dla5-expanded --timeout 90
python scripts/prepare_corridor_instance.py
```

The local Amazon files contain 9,164 unique routes, 20 fewer than the published
9,184 (the evaluation split has 3,052 of 3,072). Overpass is a live service, so a
re-download can differ in checksum or content from the tracked cache.
Preparation never changes source data: unknown building heights stay null and
scenario assumptions are saved separately. See [data handling](data/README.md).

The small Phase 1 instance uses 2 stops at least 100 m from the depot and a
250 m map margin; see `prepare_instance.py --help`. Open
`outputs/phase1/dla5-n2-87ff14688b/locations.html` for the proposed locations.
Reference lines in these previews are not optimized trajectories.

## Open the height editor and simulation

```bash
python scripts/viewer.py
```

Open <http://127.0.0.1:8765> in your browser. This is a running local app with a
Python optimization backend; opening the HTML source file does not run it. The app
builds and solves the scenario on start (roughly 15–45 s depending on the machine).
All map and Plotly assets are local; no network is needed.

- Right-click an orange building in the top view (or a hovered building in 3D)
  to inspect/edit it. Queue a height, then **Apply edits & optimize**.
- Shift-click/right-click to select multiple unknown-height buildings. Use
  **Select all unknown**, then **Queue addition** with 5 m to apply +5 m to all.
- Bulk absolute heights, reset selected overrides and reset all are also available.
- Height/levels-tagged buildings stay read-only. Only missing-height assumptions
  change; original OSM data stays intact. Submitted overrides persist under the
  viewer's output directory (`outputs/viewer/dla5-urban-n3/height-overrides.json`)
  across restarts; delete that file to reset.
- Applying edits stops playback, rebuilds the corridors and solves again. Failed
  jobs remove the previous trajectory from the current display. A height change
  need not change the path if it does not change any active obstacle constraints.
- Toggle translucent corridors and guide paths. Height ×6 is a display-only
  exaggeration; exported positions retain metre units. The time slider uses exact
  constant-acceleration interpolation. Zoom/pan the top view to select small buildings.

## Reproduce the main experiment without the editor

```bash
python scripts/solve_corridors.py
python -m pytest -q
node tests/check_viewer_ui.cjs
```

The CLI saves `overview.png`, `diagnostics.png`, trajectories, verification,
corridors, source provenance and scenario assumptions under
`outputs/corridors/dla5-urban-n3/`. Free-ground pads are modeled proxies for
available lawn/open space; their actual access is unverified. Terrace contact is
used only if the nearby-ground search fails. The default example uses ground
pads for every launch and landing. Terrain is flat and limits are illustrative.
See [phase 3 status](docs/phase3-status.md) for the formulation and measurements.

## Earlier overhead baseline

```bash
python scripts/solve_independent.py
```

Open `outputs/independent/dla5-overhead/preview.html` in a browser. It is
self-contained and works offline, with play/pause, a time slider, 3D paths and
a synchronized top view. Orange buildings have assumed heights. `diagnostics.png`
shows motion and separation traces.

Change `configs/dla5-overhead.json` or use `--config` and `--output` for another
scenario. Defaults use a 60 s horizon, 60 intervals, rest-to-rest endpoints at
30 m, separated starts 12 m apart, and a fixed 25–60 m overhead corridor.
All physical limits and margins here are illustrative course-model choices.
Takeoff, landing and terrain are excluded. This baseline is **not jointly
feasible** (minimum separation 9.9225 m against 10 m); the failure is
deliberately preserved as a regression target for SCP.

Saved outputs include scenario/provenance, modeled buildings, corridor,
trajectory arrays, solver metadata and verification results. Failed solves
write a status without fake trajectory arrays.

## GitHub workflow

Commit and push directly to `main` for this course project. Run the environment
check when changing dependencies. Review `git diff --cached --stat` before
committing. Keep source, configuration, tests and data in Git.
`.gitignore` excludes the two large per-split Amazon copies (the merged file
replaces them), virtual environments, credentials, viewer height overrides and
generated runs in `outputs/`.

The viewer needs a Python host. Standalone Plotly HTML exports can be hosted on
GitHub Pages.

## Data and interpretation

OSM data is ODbL and requires attribution (© OpenStreetMap contributors). Amazon's
challenge data is licensed CC BY-NC 4.0, so this repository is for non-commercial
use only; see [data/README.md](data/README.md).
The objective is squared-acceleration **control effort**, an energy proxy, not a
calibrated battery-consumption model. SCP provides a candidate local solution;
independent verification determines whether it can be labeled feasible.
