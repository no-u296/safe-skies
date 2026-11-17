# Safe Skies: Trajectory Optimization for Collision-Free Multi-Drone Delivery

**Course Project:** Optimization Methods  
**Authors:** Amogh Gurudatta, Surya Kiran Basava, Varshini Praveen, and Varshini Balaji  

Safe Skies plans collision-free trajectories for a small fleet of delivery drones flying
through a real city block. Depot and dropoff locations come from the Amazon Last-Mile Routing
Research Challenge (depot DLA5, Southern California, about 33.94° N, 117.30° W); 1,510
buildings come from OpenStreetMap. The project measures the **price of realism**: how much
extra control effort it costs to go from independent flight plans to jointly
collision-free ones.

## How it works

1. **Easy problem (convex QP).** Each drone gets a chain of convex corridor cells around the
   buildings and solves a minimum-effort quadratic program on its own (exact double-integrator
   dynamics, speed and acceleration limits). Solved with Clarabel, and from scratch with a
   log-barrier method (Newton, gradient and coordinate descent) in `descent.py`.
2. **Hard problem (non-convex).** Adding ‖pᵢ(t) − pⱼ(t)‖ ≥ 10 m for every pair makes the
   problem non-convex. Sequential convex programming (`scp.py`) linearizes it into safe
   halfspace cuts, with a trust region, penalized slack, and a launch-delay search when
   drones share a depot corridor.
3. **Verification.** Every trajectory is checked in continuous time (exact closest approach
   between knots), and the easy-problem optimum gets a solver-independent KKT certificate.

Full pipeline and equations: [docs/formulation.md](docs/formulation.md).

## Headline result

Main scenario `dla5-urban-n3`: 3 drones, T = 240 s, D_safe = 10 m.

| | Effort J (m²/s³) | Closest pair (m) | Collision-free? |
| :--- | ---: | ---: | :---: |
| Independent QPs | 89.1246 | 1.95 | no |
| Independent QPs, same launch timing | 88.8042 | 8.72 | no |
| **Coordinated SCP** (drone 3 launches 16 s later) | **88.8259** | **10.00** | **yes** |

Price of realism: **+0.0245 %** (+2.6 % with five drones; +14.8 % at D_safe = 20 m, wider than the
≤ 10 m corridors). All tables, solver comparisons, sweeps and shadow prices:
[docs/results.md](docs/results.md).

## Quick start

### Prerequisites

- **Python 3.11+** (developed and verified on Python 3.14)
- **Node.js** (required only for running the browser viewer UI handler tests)
- All processed datasets and cached OSM footprints are tracked in Git—no internet connection, API keys, or commercial solver licenses are required.

### Setup (Linux / macOS)

```bash
bash scripts/setup.sh                    # Creates .venv, installs [dev,viz], runs checks & ruff
source .venv/bin/activate
```

### Setup (Windows — Git Bash)

```bash
python -m venv .venv
source .venv/Scripts/activate
python -m pip install -e '.[dev,viz]'
python scripts/check_environment.py      # Verifies Shapely/PyProj, OSQP, and Clarabel
```

### Verification & Execution Commands

```bash
# 1. Run full automated test suite (56 pytest tests + Node viewer UI test + Ruff linter)
python -m pytest -q
node tests/check_viewer_ui.cjs
ruff check src scripts tests

# 2. Solve Easy Problem (Independent QPs -> outputs/corridors/dla5-urban-n3/)
python scripts/solve_corridors.py

# 3. Solve Hard Problem (Coordinated SCP -> outputs/coordinated/dla5-urban-n3/)
python scripts/solve_coordinated.py

# 4. Run Easy-Problem Solver Comparison (Clarabel vs. Barrier+Newton vs. Barrier+GD)
python scripts/compare_easy_methods.py

# 5. Newton / equality-constrained Newton / barrier analyses and shadow prices
python scripts/newton_analysis.py              # real drone 1 -> outputs/newton/
python scripts/newton_analysis.py --synthetic  # includes gradient (Armijo/Wolfe) and coordinate descent
python scripts/shadow_prices.py                # duals of the saved coordinated run

# 6. Run Full Parameter Sweep (fleet size, D_safe, horizon, lanes vs free altitude, unknown heights)
python scripts/run_experiments.py --include-n5

# 7. Gather every figure for slides and the report -> outputs/figures/
python scripts/collect_figures.py

# Or execute the entire pipeline in one logged script:
bash scripts/run_all.sh
```

### Interactive viewer

```bash
python scripts/viewer.py   # then open http://127.0.0.1:8765
```

- **Compare solutions:** toggle **Coordinated (SCP)** / **Independent (QP)** to see
  closest-approach conflict markers (red ✕), show the corridor cells, and scrub through the
  trajectories. A strip of key results (status, effort, price of realism, closest pair, launch
  delay, solve time) sits above the scene.
- **Playback:** speed 1×–16×; **Space** play/pause, **←/→** step 1 s (Shift: 10 s), **Home**
  restart. The live telemetry panel shows each drone's phase, altitude and speed, and the current
  distance of every pair against D_safe. **Iso / Top / Side** set the 3D camera; on the map the
  flown part of each route is bold and hovering a building shows its height.
- **Height editing:** the 191 buildings with no height tag are orange (default 20 m).
  Right-click one in the 2D view (or Shift-click / **Select all unknown**) to set a height,
  then **Apply edits & optimize** to rebuild corridors and trajectories live.
- **Result cache:** a cold coordinated solve takes about 50 s, so finished results are saved to
  `outputs/viewer/dla5-urban-n3/cache/` and reused when the inputs, settings, height edits and
  solver code are all unchanged. Restarting the viewer or re-applying a known edit is then
  instant (status line: *⚡ from cache*). Delete that folder to force a fresh solve. The CLI
  scripts do not use this cache.

Full details, HTTP interface and a viva demo script: [docs/viewer.md](docs/viewer.md).

## Repository structure

```text
├── configs/                  # Editable scenario JSONs (dla5-urban, dla5-urban-n5, dla5-overhead, dla5-corridors)
├── data/
│   ├── raw/                  # Merged Amazon DLA5 routes (.json.gz) and SHA-256 verified OSM caches
│   └── processed/            # Pre-built scenario instances (dla5-n2, dla5-urban-n3, dla5-urban-n5)
├── docs/                     # Implementation plan, mathematical derivations, phase notes & phase5-results.md
├── outputs/                  # Generated trajectories, diagnostics, plots & sweep CSVs (git-ignored)
├── scripts/                  # CLI entry points for environment setup, data prep, solvers, sweeps & viewer
├── src/safe_skies/
│   ├── data.py, osm.py, geometry.py        # WGS84 -> local UTM metres & 3D building extrusion
│   ├── planning.py                         # Ground pad search & overlapping convex corridor builder
│   ├── solvers.py                          # Per-drone convex QP formulation (CVXPY / Clarabel / OSQP)
│   ├── descent.py                          # From-scratch barrier method: Newton, KKT-system Newton, gradient & coordinate descent
│   ├── scp.py                              # Coordinated SCP solver with hyperplane cuts & launch retiming
│   ├── verification.py                     # Continuous-time verifier and KKT optimality certificate
│   ├── experiments.py                      # Automated sweep runner and Price-of-Realism aggregator
│   ├── viewer.py, visualization.py         # Local HTTP server and standalone 3D HTML/PNG plotters
│   └── overhead.py                         # Two-drone overhead regression baseline
├── report/                   # LaTeX report draft (figures from outputs/figures)
└── tests/                    # 56 pytest unit/integration tests and Node.js viewer UI test suite
```

## Documentation

| Doc | What's in it |
| :--- | :--- |
| [formulation.md](docs/formulation.md) | Pipeline stages, dynamics, easy QP, SCP, price-of-realism definition |
| [results.md](docs/results.md) | Main scenario, solver comparison, course-method analyses, parameter sweeps |
| [viva-guide.md](docs/viva-guide.md) | Theory primer, code walkthrough with line references, likely questions |
| [viva-explained.md](docs/viva-explained.md) | The same theory and code walkthrough in plain words, with analogies |
| [viva-mock-sequence.md](docs/viva-mock-sequence.md) | Viva: the likely order of questions with model answers (mock run-through) |
| [board-formulation.md](docs/board-formulation.md) | One-page version of the maths to reproduce on a board (viva) |
| [viva-project-qa.md](docs/viva-project-qa.md) | Viva: data choices, method choices, problems faced, overall idea |
| [viewer.md](docs/viewer.md) | Interactive viewer: controls, result cache, HTTP interface, viva demo script |
| [implementation-plan.md](docs/implementation-plan.md) | Original plan and design decisions |
| Phase notes | [1 Data](docs/phase1-status.md) · [2 Independent QP](docs/phase2-status.md) · [3 Corridors & editor](docs/phase3-status.md) · [4 Coordinated SCP](docs/phase4-status.md) · [5 Notes](docs/phase5-status.md) / [results](docs/phase5-results.md) · [6 Methods & analysis](docs/phase6-status.md) |
| [data/README.md](data/README.md) | Data provenance, licences, checksums |

## Data attribution

Map building geometries © OpenStreetMap contributors, available under the Open Database License (ODbL). Delivery depot and dropoff coordinates are derived from the Amazon Last-Mile Routing Research Challenge dataset, licensed under CC BY-NC 4.0 for non-commercial academic research only. See [Data Policy](data/README.md) for full provenance and checksum details.
