# Safe Skies: collision-free multi-drone delivery

**Optimization Methods course project** — Surya Kiran Basava, Amogh Gurudatta,
Varshini Praveen, and Varshini Balaji.

Safe Skies optimizes trajectories for a fixed assignment of drones to delivery stops.
Real Amazon DLA5 depot/dropoff coordinates and cached OpenStreetMap buildings define
an urban scenario. Independent convex quadratic programs minimize squared acceleration
inside fixed obstacle-free corridors. Sequential convex programming (SCP) adds
inter-drone separation, with an outer search over corridor timing. A separate verifier
checks the continuous piecewise-quadratic trajectories.

The objective is control effort in m²/s³, not measured battery energy. Feasibility is
relative to the saved geometry and height assumptions.

## Main result

Three drones, 240 s, 240 intervals, 1,510 buildings, required separation 10 m:

| Plan | Effort J (m²/s³) | Closest pair (m) | Jointly feasible? |
| --- | ---: | ---: | --- |
| Independent, original timing | 89.124611 | 1.946176 | No |
| Independent, selected timing | 88.804168 | 8.717 | No |
| Coordinated SCP | 88.825898 | 9.999999 | Yes, within 1e-4 tolerance |

The selected timing adds 16 s to drone 3's takeoff-cell allocation. This is a corridor
schedule change, not a constraint forcing the drone to remain stationary for 16 s.
The price of realism is **+0.024469%** against the independent optimum with the
**same timing**. These objectives were reproduced on Python 3.12.3 during the
workspace audit. Historical sweeps include five drones (+2.60%) and 20 m separation
(+14.79%); see [PROJECT_REPORT.md](PROJECT_REPORT.md) for methodology, evidence,
benchmark scope, and limitations.

## Setup

Run commands from the repository root. Supported Python range: **3.11 ≤ Python < 3.15**.
Python 3.12.3 was checked in this audit; the original benchmark notes used Python 3.14.
Node.js is needed only for the JavaScript UI handler tests. Normal execution uses
tracked datasets and needs no network, credentials, or commercial solver. Installing
packages requires access to a package index unless dependencies are already cached.

Linux/macOS:

```bash
bash scripts/setup.sh
source .venv/bin/activate
```

Portable manual setup (Windows Git Bash activation shown separately):

```bash
python -m venv .venv
source .venv/bin/activate             # Windows Git Bash: source .venv/Scripts/activate
python -m pip install -e '.[dev,viz]'
python scripts/check_environment.py
```

Core dependencies are NumPy, SciPy, CVXPY, OSQP, Clarabel, Shapely, and pyproj.
The `viz` extra adds Plotly/Matplotlib and is needed for the viewer, plotting CLIs,
and complete tests. The `dev` extra adds pytest/Ruff. `pyproject.toml` defines the
supported ranges; `requirements-lock.txt` is the verified Linux/Python 3.12 version
snapshot, including transitive dependencies for both extras. It has no package hashes
and does not promise identical resolution on other platforms. To use that snapshot:

```bash
python -m pip install -r requirements-lock.txt
python -m pip install -e '.[dev,viz]' --no-deps
```

## Verify and run

```bash
python scripts/check_environment.py
python -m pytest -q                  # 56 tests, including a local HTTP server
node tests/check_viewer_ui.cjs
ruff check src scripts tests

python scripts/solve_corridors.py    # independent QPs + overview/diagnostics
python scripts/solve_coordinated.py  # SCP + baseline comparisons + diagnostics
python scripts/viewer.py             # open http://127.0.0.1:8765; Ctrl+C stops it
```

The HTTP test needs permission to bind a loopback socket. Outputs go to
`outputs/corridors/dla5-urban-n3/`, `outputs/coordinated/dla5-urban-n3/`, and
`outputs/viewer/dla5-urban-n3/`, respectively. `--config`, `--output`, and (for the
solver CLIs) `--overrides` customize runs; use `--help` for details. Specify a distinct
output directory when changing scenarios. The earlier hover-only regression runs with
`python scripts/solve_independent.py --coordinate`.

Analysis and full reproduction:

```bash
python scripts/compare_easy_methods.py                  # QP / barrier Newton / gradient
python scripts/compare_easy_methods.py --skip-gradient  # faster second-order comparison
python scripts/newton_analysis.py                      # real drone 1
python scripts/newton_analysis.py --synthetic            # includes first-order variants
python scripts/shadow_prices.py                         # needs saved coordinated run
python scripts/run_experiments.py --include-n5           # tracked five-stop input included
python scripts/run_experiments.py --only n2,n3            # selected cases; merges summary
python scripts/collect_figures.py                        # gather available generated PNGs
bash scripts/run_all.sh --with-n5                        # full pipeline, logs, measured docs
```

The full pipeline can take tens of minutes or longer depending on hardware and BLAS
threading. Runtimes in the report are measurements, not execution guarantees.
`run_all.sh` rewrites the four generated analysis tables in `docs/`. Figure collection
lists missing sources; run their generators first.

## Data preparation

All three processed instances, both OSM caches, and the compressed 9,164-route Amazon
merge are tracked. The source splits are unnecessary for normal execution.

```bash
python scripts/prepare_instance.py                      # rebuild small two-stop input
python scripts/prepare_corridor_instance.py --n 3        # rebuild urban main input
python scripts/prepare_corridor_instance.py --n 5        # rebuild nested five-stop input
```

These commands overwrite derived data; they are optional for reproduction. Fetching a
new region or importing original route splits is documented in [data/README.md](data/README.md).

## Viewer

Toggle independent/coordinated plans, inspect conflicts, display corridors, and play or
scrub trajectories. Space toggles playback; arrows step time; Home restarts. Camera
presets and live telemetry help inspect the same verified trajectories used by the CLI.

Unknown-height buildings are editable: right-click or Shift-select, queue heights, then
apply edits to optimize. Recorded/levels-derived heights are protected. Applied edits
persist in `outputs/viewer/<output-name>/height-overrides.json`; the default output path
is fixed by the CLI, not inferred from `--config`. Completed solves are cached by inputs,
settings, edits, and solver source; cache hits reuse the earlier verification. See
[docs/viewer.md](docs/viewer.md) for controls and HTTP behavior.

## Directory structure

```text
configs/                    four scenario JSON configurations
data/raw/amazon/            merged routes, manifest, source notice and licence
data/raw/osm/               expanded urban and small-instance Overpass caches
data/processed/             small N=2, urban N=3 and urban N=5 inputs
docs/                       formulation, results, analysis tables, viewer and viva guides
outputs/                    ignored generated runs/cache and local height overrides
scripts/                    setup, data preparation, solves, analysis and figure collection
src/safe_skies/              Python package
  data.py, osm.py, geometry.py     route selection, cached downloads, metric geometry
  planning.py, overhead.py         surface corridors and overhead regression
  solvers.py, descent.py, scp.py   QPs, course solvers and coordination
  verification.py                 continuous feasibility and numerical KKT checks
  experiments.py                  shared runners, metrics and JSON output
  preview.py, visualization.py     standalone previews and plots
  viewer.py, web/                 HTTP editor, HTML/CSS/JavaScript assets
report/PROJECT_REPORT.tex   comprehensive LaTeX report with eight included figures
PROJECT_REPORT.md           comprehensive model, implementation and experiment report
tests/                      numerical/geometry/HTTP tests and Node UI handler tests
```

## Documentation and attribution

- [Illustrated LaTeX report](report/PROJECT_REPORT.tex) and [build instructions](report/README.md).
- [Markdown report](PROJECT_REPORT.md): complete technical account and experimental results.
- [Formulation](docs/formulation.md) and [results](docs/results.md): concise model and benchmark tables.
- [Viva guide](docs/viva-guide.md) and [board formulation](docs/board-formulation.md): study aids.
- [Viewer](docs/viewer.md): usage, cache and API.
- [Data provenance](data/README.md): sources, checksums and assumptions.
- Generated historical analyses: [solver comparison](docs/phase5-results.md),
  [real Newton](docs/phase6-results.md), [synthetic methods](docs/phase6-results-synthetic.md),
  [shadow prices](docs/phase6-shadow-prices.md).

Building data © OpenStreetMap contributors, ODbL. Amazon Last Mile Routing Research
Challenge data is CC BY-NC 4.0. Source licence/notice files are retained with the data.
