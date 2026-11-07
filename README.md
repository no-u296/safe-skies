# Safe Skies

Trajectory Optimization for Collision-Free Multi-Drone Delivery. An optimization
course project by Amogh Gurudatta, Surya Kiran Basava, Varshini Praveen, and
Varshini Balaji.

Plan delivery flights using real Amazon depot/dropoff coordinates and
OpenStreetMap buildings. Compare independent convex trajectories with jointly
coordinated trajectories, verify feasibility, and visualize the results.

**Current status (5 November 2026):** the main example uses three real DLA5
destinations 1.09–1.64 km away and 1,510 mapped buildings. Independent flights
take off from separate nearby free-ground pads, follow fixed convex corridor
chains around obstacles / above sufficiently low roofs, and land at surface
pads. Continuous-time individual feasibility passes. Pairwise conflicts remain;
coordinated SCP is next. A local browser editor supports right-click height
editing, multiple selections, bulk changes and re-optimization. Of the buildings,
728 heights are recorded, 591 use levels × 3 m, and 191 remain editable
assumptions (20 m initially). The earlier overhead example is retained for regression.

## Read first

- [Implementation plan](docs/implementation-plan.md): phases, decisions, acceptance checks, and visualization.
- [Phase 1 results](docs/phase1-status.md): proposed instance, measured geometry coverage, and remaining work.
- [Independent solver results](docs/phase2-status.md): scenario assumptions, formulation, verification and next steps.
- [Current corridor/editor results](docs/phase3-status.md): longer routes, surface endpoints, height editing and reproduction.
- [Master context](master.md): original handoff and working formulation.
- [Proposal PDF](Safe-Skies-Trajectory-Optimization-for-Collision-Free-Multi-Drone-Delivery.pdf): Part 1 presentation.
- [Data policy](data/README.md): local inputs, provenance, and redistribution.

## Development setup

Use Python 3.11 or 3.12. From the repository root:

```bash
bash scripts/setup.sh
```

This uses the existing `.venv`, installs all dependencies, checks both solvers
and visualization imports, and downloads the master's sample LA building area.
The sample area is not the final experiment selection.
Activate afterward with `source .venv/bin/activate`.
On Windows, create/activate a venv and run `python -m pip install -e '.[dev,viz]'`,
then `python scripts/check_environment.py`.
The environment check solves a tiny known QP with both OSQP and Clarabel; it
does not run the drone project. No paid solver or API key is required by the
proposed baseline stack. Record installed versions when running experiments;
the version ranges in `pyproject.toml` are not an exact lock.

The local Amazon dataset contains 9,164 unique routes, 20 fewer than the
published total. Import the Amazon inputs separately on a fresh checkout.
The setup script downloads the sample LA map. Follow the Phase 3 reproduction
steps to prepare the expanded DLA5 map and three-stop scenario used by the viewer.
See [data handling](data/README.md) and [main scenario setup](docs/phase3-status.md#reproduction-and-validation).

## Repository layout

```text
src/safe_skies/       Data, geometry, models, solver, verification and visualization
scripts/             Setup, data preparation and independent experiment entry points
configs/             Explicit, editable demonstration assumptions
docs/                Implementation plan, formulation and measured results
data/raw/            Local source datasets and cached OSM responses (ignored)
data/processed/      Local instances derived from source data (ignored)
outputs/             Local run artifacts, plots, and exports (ignored)
```

## Prepare the first data instance

```bash
.venv/bin/python scripts/prepare_instance.py
.venv/bin/python -m pytest -q
```

Open `outputs/phase1/dla5-n2-738bfaccc9/locations.html` for the proposed locations
and `outputs/phase1/osm-sample-la.html` for the separate building sample. These are
offline previews; reference lines are not optimized trajectories.

The matching DLA5 cache is already available. To reproduce it on a new checkout
or refresh the preview from a network-enabled terminal:

```bash
.venv/bin/python scripts/prepare_instance.py --download
```

The default selection uses two distinct stops at least 100 m from the depot and
a 250 m map margin. These are proposed data-selection settings; see `--help` to
change them. Unknown building heights stay null until a height policy is agreed.

## Open the height editor and simulation

```bash
.venv/bin/python scripts/viewer.py
```

Open **http://127.0.0.1:8765** in your browser. This is a running local app;
opening the HTML source file in ChatGPT does not run its Python optimization backend.
The app initially builds and solves the scenario, typically taking 30–45 seconds
on this machine. All map and Plotly assets are local; no network is needed once
the inputs are cached.

- Right-click an orange building in the top view (or a hovered building in 3D)
  to inspect/edit it. Queue a height, then **Apply edits & optimize**.
- Shift-click/right-click to select multiple unknown-height buildings. Use
  **Select all unknown**, then **Queue addition** with 5 m to apply +5 m to all.
- Bulk absolute heights, reset selected overrides and reset all are also available.
- Height/levels-tagged buildings stay read-only. Only missing-height assumptions
  change; original OSM data stays intact. Submitted overrides persist under the
  viewer's output directory across restarts.
- Applying edits stops playback, rebuilds the corridors and solves again. Failed
  jobs remove the previous trajectory from the current display. A height change
  need not change the path if it does not change any active obstacle constraints.
- Toggle translucent corridors and guide paths. Height ×6 is a display-only
  exaggeration; exported positions retain metre units. The time slider uses exact
  constant-acceleration interpolation. Zoom/pan the top view to select small buildings.

To reproduce the main experiment without the editor:

```bash
.venv/bin/python scripts/solve_corridors.py
.venv/bin/python -m pytest -q
node tests/check_viewer_ui.cjs
```

The CLI saves `overview.png`, `diagnostics.png`, trajectories, verification,
corridors, source provenance and scenario assumptions under
`outputs/corridors/dla5-urban-n3/`. Free-ground pads are modeled proxies for
available lawn/open space; their actual access is unverified. Terrace contact is
used only if the nearby-ground search fails. The default example uses ground
pads for every launch and landing. Terrain is flat and limits are illustrative.
See [reproduction instructions](docs/phase3-status.md) to fetch/rebuild inputs
on a new checkout.

## Earlier overhead baseline

```bash
.venv/bin/python scripts/solve_independent.py
.venv/bin/python -m pytest -q
```

Open `outputs/independent/dla5-overhead/preview.html` in a browser. It is
self-contained and works offline, with play/pause, a time slider, 3D paths and
a synchronized top view. Orange buildings have assumed heights. The scene
uses inflated footprint wireframes; it is an incremental viewer, not the final
Streamlit comparison app. `diagnostics.png` shows motion and separation traces.

Change `configs/dla5-overhead.json` or use `--config` and `--output` for another
scenario. Defaults use a 60 s horizon, 60 intervals, rest-to-rest endpoints at
30 m, separated starts 12 m apart, and a fixed 25–60 m overhead corridor.
All physical limits and margins here are illustrative course-model choices.
Takeoff, landing and terrain are excluded. The independent baseline is **not
jointly feasible**; its separation failure is deliberately preserved for SCP.

Saved outputs include scenario/provenance, modeled buildings, corridor,
trajectory arrays, solver metadata and verification results. Failed solves
write a status without fake trajectory arrays. The standalone HTML needs no
server; optimization requires the installed Python dependencies.

## GitHub workflow

Commit and push directly to `main` for this course project. Run the environment
check when changing dependencies. Review `git diff --cached --stat` before
committing. Keep the proposal PDF, source, configuration and tests in Git.
`.gitignore` excludes datasets, derived instances, virtual environments,
credentials, height overrides and generated runs.

Run `scripts/viewer.py` locally for editing and re-optimization. The app uses a
Python backend. Standalone Plotly HTML exports can be hosted on GitHub Pages.

## Data and interpretation

OSM data requires attribution and has ODbL obligations. Amazon's challenge data
is licensed CC BY-NC 4.0; see [data/README.md](data/README.md).
The objective is squared-acceleration **control effort**, an energy proxy, not a
calibrated battery-consumption model. SCP provides a candidate local solution;
independent verification determines whether it can be labeled feasible.
