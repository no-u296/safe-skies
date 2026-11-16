# Safe Skies: Trajectory Optimization for Collision-Free Multi-Drone Delivery

**Course Project:** Optimization Methods  
**Authors:** Amogh Gurudatta, Surya Kiran Basava, Varshini Praveen, and Varshini Balaji  

Safe Skies is an end-to-end trajectory optimization, continuous-time verification, and interactive 3D visualization framework for autonomous multi-drone urban package delivery. Grounded in real depot and dropoff coordinates from the Amazon Last-Mile Routing Research Challenge (DLA5, Riverside/Los Angeles metropolitan area) and 1,510 reconstructed 3D building geometries from OpenStreetMap (OSM), the system systematically quantifies the **"Price of Realism"**—the additional control effort required when transitioning from idealized independent flight plans to jointly coordinated, collision-free multi-drone trajectories.

---

## 1. System Architecture & Pipeline Overview

The pipeline converts raw geographic coordinates and building footprints into verified 3D trajectories through five modular stages:

1. **Geographic Projection & 3D Obstacle Reconstruction (`data.py`, `osm.py`, `geometry.py`):**
   - Filters real Amazon delivery routes (`merged_route_data.json.gz`, 9,164 unique routes) around depot `DLA5` (`33.9425° N, 117.2945° W`) and projects WGS84 latitude/longitude coordinates into a local East-North-Up (ENU) metric frame.
   - Reconstructs 1,510 3D building extrusions from OSM Overpass caches (`728` explicit `height` tags, `591` estimated from `building:levels × 3 m`, and `191` unknown-height buildings initialized to an editable `20 m` baseline).
2. **Surface Pad Selection & Convex Corridor Decomposition (`planning.py`):**
   - Searches for obstacle-free ground takeoff/landing pads near the depot and customer dropoffs (falling back to clear building rooftops only if ground space is unavailable).
   - Decomposes the obstacle-free airspace into a sequence of overlapping 3D axis-aligned convex boxes $\mathcal{C}_{i,m}$ for each drone $i$, enforcing a `3.0 m` horizontal clearance and `2.0 m` vertical clearance around every building.
3. **Easy Problem — Convex Independent Trajectory Optimization (`solvers.py`, `descent.py`):**
   - Solves a decoupled minimum-control-effort Quadratic Program (QP) for each drone inside its assigned convex corridor chain, ignoring other drones.
   - Implemented both via interior-point/operator-splitting solvers (**Clarabel** and **OSQP** via CVXPY) and from scratch using custom **logarithmic-barrier methods with Newton's method and backtracking gradient descent**.
4. **Hard Problem — Non-Convex Coordinated Optimization (`scp.py`):**
   - Enforces pairwise minimum separation $\Vert{}p_i(t) - p_j(t)\Vert{}_2 \ge D_{\text{safe}}$ across all continuous times $t \in [0, T]$ using **Sequential Convex Programming (SCP)** with inner-approximation supporting-hyperplane linearizations, trust regions, soft-constraint slack penalties, between-knot sub-interval refinement, and staggered launch-delay retiming.
5. **Continuous-Time Verification & Interactive Visualization (`verification.py`, `viewer.py`, `visualization.py`):**
   - Audits every trajectory in continuous time between discrete knots by solving exact quartic polynomial root equations for pairwise closest approach and checking box/obstacle containment.
   - Serves an offline local web application (`[http://127.0.0.1:8765](http://127.0.0.1:8765)`) for 3D playback, conflict inspection, and live building-height sensitivity editing.

---

## 2. Mathematical Formulations

### Dynamics & Kinematic Constraints
Each drone $i \in \{1, \dots, N\}$ operates over a horizon $T$ divided into $K$ uniform intervals of step $\Delta t = T / K$. Under piecewise-constant acceleration controls $u_i[k] \in \mathbb{R}^3$, position $p_i[k] \in \mathbb{R}^3$ and velocity $v_i[k] \in \mathbb{R}^3$ evolve via exact double-integrator kinematics:

$$p_i[k+1] = p_i[k] + \Delta t\, v_i[k] + \frac{1}{2}\Delta t^2\, u_i[k], \qquad v_i[k+1] = v_i[k] + \Delta t\, u_i[k], \qquad k = 0, \dots, K-1$$

All trajectories satisfy:
- **Boundary Conditions:** Rest-to-rest takeoff and landing ($p_i[0] = p_{i,\text{start}}$, $p_i[K] = p_{i,\text{goal}}$, $v_i[0] = v_i[K] = 0$).
- **Velocity & Acceleration Limits:** $\Vert{}v_i[k]\Vert{}_\infty \le v_{\max} = 10.0\text{ m/s}$ and $\Vert{}u_i[k]\Vert{}_\infty \le u_{\max} = 3.0\text{ m/s}^2$.
- **Convex Corridor Containment:** Each interval $k$ is assigned to a convex box $\mathcal{C}_{i, m(k)} = [\underline{x}_{i,m}, \overline{x}_{i,m}] \times [\underline{y}_{i,m}, \overline{y}_{i,m}] \times [\underline{z}_{i,m}, \overline{z}_{i,m}]$ such that $p_i[k], p_i[k+1] \in \mathcal{C}_{i, m(k)}$. Because $\mathcal{C}_{i,m}$ is convex and $p_i(t)$ is quadratic over $[t_k, t_{k+1}]$, vertex containment guarantees obstacle avoidance throughout the continuous interval (verified with exact parabolic altitude extrema checks).

### Easy Problem: Independent Convex QP
Ignoring inter-drone separation yields $N$ separable strictly convex Quadratic Programs minimizing total squared-acceleration control effort (an energy proxy):

$$\min_{\{p_i, v_i, u_i\}} \quad J = \sum_{i=1}^N \sum_{k=0}^{K-1} \Delta t\, \Vert{}u_i[k]\Vert{}_2^2 \quad \text{subject to dynamics, box limits, and } p_i[k] \in \mathcal{C}_{i, m(k)}$$

In `src/safe_skies/descent.py`, this inequality-constrained QP is also solved from scratch by eliminating equality constraints onto the nullspace of the dynamics/boundary equations and minimizing the log-barrier objective $\phi_t(w) = t \cdot f(w) - \sum_{r} \log(-g_r(w))$ across barrier parameter updates $t \leftarrow \mu t$ using damped Newton steps versus backtracking gradient descent.

### Hard Problem: Coordinated Non-Convex SCP
Adding pairwise collision avoidance introduces non-convex quadratic constraints for all pairs $1 \le i < j \le N$:

$$\Vert{}p_i(t) - p_j(t)\Vert{}_2 \ge D_{\text{safe}} = 10.0\text{ m}, \qquad \forall t \in [0, T]$$

At SCP iteration $\ell$, around nominal trajectories $\hat{p}_i^{(\ell)}$, the separation constraint is replaced by a conservative inner-approximation halfspace cut along unit normal $\hat{n}_{ij}[k] = \frac{\hat{p}_i^{(\ell)}[k] - \hat{p}_j^{(\ell)}[k]}{\Vert{}\hat{p}_i^{(\ell)}[k] - \hat{p}_j^{(\ell)}[k]\Vert{}_2}$ with non-negative slack $s_{ij}[k] \ge 0$ and trust region $\Vert{}p_i[k] - \hat{p}_i^{(\ell)}[k]\Vert{}_\infty \le \rho^{(\ell)}$:

$$\left(\hat{n}_{ij}[k]\right)^\top \left(p_i[k] - p_j[k]\right) + s_{ij}[k] \ge D_{\text{safe}} + \delta_{\text{chord}}$$

When shared depot corridors prevent spatial separation at simultaneous departure, `coordinate()` searches staggered launch delays $\tau_i \in \{0, 4, 8, 12, 16\}\text{ s}$ and evaluates the **Price of Realism**:

$$\text{Price of Realism (\%)} = \frac{J_{\text{coordinated}} - J_{\text{independent}}}{J_{\text{independent}}} \times 100\%$$

---

## 3. Experimental & Benchmark Results

### Main Urban Scenario (`dla5-urban-n3`: $N = 3$, $T = 240\text{ s}$, $K = 240$, 1,510 Buildings)
Three drones deliver packages from distinct free-ground depot pads to real dropoffs (`LY` at `1.64 km`, `HT` at `1.09 km`, and `EN` at `1.56 km`):

| Formulation / Method | Total Effort $J$ ($\text{m}^2/\text{s}^3$) | Pairwise Minima (m) | Continuous Verification | Wall Time | Key Outcome |
| :--- | :---: | :---: | :---: | :---: | :--- |
| **Independent QP (Clarabel)** | `89.1246` | `9.285`, `1.946`, `18.152` | **Infeasible** (`< 10.0 m`) | `0.5 s` | Drones 0 & 2 pass within `1.95 m` near depot |
| **Coordinated SCP (Clarabel)** | `88.8259` | `10.000`, `10.000`, `11.391` | **Verified Feasible** | `~90 s` | Drone 3 delayed by `16 s`; **Price of Realism: +0.0245%** |

### Easy-Problem Solver Comparison (`docs/phase5-results.md`)
Comparing commercial/open-source interior-point solvers against custom course implementations on the exact same `dla5-urban-n3` independent QP:

| Method | Total Effort $J$ ($\text{m}^2/\text{s}^3$) | Optimality Gap vs. Clarabel | Total Iterations | Wall Time | Status |
| :--- | :---: | :---: | :---: | :---: | :--- |
| **QP (Clarabel Reference)** | `89.1246` | `0.0000%` | `73` | `0.5 s` | `optimal` (reference) |
| **Log-Barrier + Newton** | `89.1246` | `0.0000%` | `180` | `38.5 s` | `optimal` (passes continuous verifier) |
| **Log-Barrier + Gradient Descent** | `1293.9311` | `+1351.8224%` | `26,354` | `166.6 s` | `iteration_limit` (severe Hessian ill-conditioning) |

*Key Insight:* Second-order curvature information (Newton's method) converges quadratically to the exact global optimum (`0.0000%` gap) in 180 iterations, whereas first-order gradient descent stalls due to the high condition number of coupled double-integrator spline Hessians.

### Parameter Sweeps (`outputs/experiments/summary.csv`)
| Sweep Case | Parameters | Status | $J_{\text{indep}}$ | $J_{\text{coord}}$ | Price of Realism | Min Sep (m) | Physical Interpretation |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :--- |
| `n2` | $N=2, D_{\text{safe}}=10\text{ m}, T=240\text{ s}$ | Verified | `71.4756` | `71.4837` | `+0.0113%` | `10.000` | Minor spatial nudge resolves near-miss (`9.29 m`) |
| `n3` | $N=3, D_{\text{safe}}=10\text{ m}, T=240\text{ s}$ | Verified | `89.1246` | `88.8259` | `+0.0245%` | `10.000` | `16 s` launch delay resolves shared corridor conflict |
| `dsafe-5` | $N=3, D_{\text{safe}}=5\text{ m}, T=240\text{ s}$ | Verified | `89.7710` | `89.7994` | `+0.0316%` | `5.000` | Spatial separation achieved without launch delay |
| `dsafe-15` | $N=3, D_{\text{safe}}=15\text{ m}, T=240\text{ s}$ | Verified | `88.6780` | `88.6780` | `0.0000%` | `15.307` | Corridor geometry already separates paths by `>15 m` |
| `dsafe-20` | $N=3, D_{\text{safe}}=20\text{ m}, T=240\text{ s}$ | Verified | `90.5269` | `103.9156` | **`+14.7898%`** | `20.000` | Wide lateral maneuvers inside corridors raise effort |
| `horizon-180` | $N=3, D_{\text{safe}}=10\text{ m}, T=180\text{ s}$ | Infeasible | — | — | — | — | Violates $v_{\max} = 10\text{ m/s}$ / $u_{\max} = 3\text{ m/s}^2$ limits |
| `horizon-210` | $N=3, D_{\text{safe}}=10\text{ m}, T=210\text{ s}$ | Infeasible | — | — | — | — | Insufficient time for 1.64 km route under box limits |
| `horizon-270` | $N=3, D_{\text{safe}}=10\text{ m}, T=270\text{ s}$ | Verified | `59.7844` | `59.9510` | `+0.2787%` | `10.000` | Slower cruise reduces control effort by ~32% |
| `horizon-300` | $N=3, D_{\text{safe}}=10\text{ m}, T=300\text{ s}$ | Verified | `41.8928` | `44.1258` | `+5.3302%` | `10.000` | Lowest total effort; spatial detour adds `+5.33%` |

- **Five-Drone Scaling Instance (`dla5-urban-n5`):** Built via `prepare_corridor_instance.py --n 5` with five nested real stops (`LY`, `HT`, `EN`, `QS`, `SW`) and exposed via `run_experiments.py --include-n5` as a combinatorial launch-retiming benchmark ($\binom{5}{2} = 10$ simultaneous pairwise constraints).

---

## 4. Installation & Reproduction Guide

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
# 1. Run full automated test suite (39 pytest tests + Node viewer UI test + Ruff linter)
python -m pytest -q
node tests/check_viewer_ui.cjs
ruff check src scripts tests

# 2. Solve Easy Problem (Independent QPs -> outputs/corridors/dla5-urban-n3/)
python scripts/solve_corridors.py

# 3. Solve Hard Problem (Coordinated SCP -> outputs/coordinated/dla5-urban-n3/)
python scripts/solve_coordinated.py

# 4. Run Easy-Problem Solver Comparison (Clarabel vs. Barrier+Newton vs. Barrier+GD)
python scripts/compare_easy_methods.py

# 5. Run Full Parameter Sweep (Fleet size, D_safe, and Time Horizon -> outputs/experiments/)
python scripts/run_experiments.py

# Or execute the entire pipeline in one logged script:
bash scripts/run_all.sh
```

---

## 5. Interactive 3D Viewer & Building Height Sensitivity Editor

Launch the local web server to explore the urban corridor network and test sensitivity to missing OSM building height assumptions:

```bash
python scripts/viewer.py
```

Navigate to **[http://127.0.0.1:8765](http://127.0.0.1:8765)** in any modern browser:
- **Height Sensitivity Editing:** Buildings with recorded OSM heights or floor counts are locked (gray/blue), while the 191 buildings with missing height tags are rendered in **orange** (defaulting to `20 m`). Right-click any orange building in the 2D top view (or hover in 3D) to queue a custom height, or Shift-click / **Select all unknown** to apply bulk height offsets (e.g., `+5 m`) and click **Apply edits & optimize** to recompute corridors and trajectories live.
- **Mode Comparison & Playback:** Toggle between **Coordinated (SCP)** and **Independent (QP)** modes to inspect continuous-time closest-approach violation markers, toggle translucent 3D corridor boxes, and scrub through exact constant-acceleration trajectory playback.

---

## 6. Repository Structure

```text
├── configs/                  # Editable scenario JSONs (dla5-urban, dla5-urban-n5, dla5-overhead, dla5-corridors)
├── data/
│   ├── raw/                  # Merged Amazon DLA5 routes (.json.gz) and SHA-256 verified OSM caches
│   └── processed/            # Pre-built scenario instances (dla5-n2, dla5-urban-n3, dla5-urban-n5)
├── docs/                     # Implementation plan, mathematical derivations, phase notes & phase5-results.md
├── outputs/                  # Generated trajectories, diagnostics, plots & sweep CSVs (git-ignored)
├── scripts/                  # CLI entry points for environment setup, data prep, solvers, sweeps & viewer
├── src/safe_skies/
│   ├── data.py, osm.py, geometry.py        # WGS84 -> ENU metric projection & 3D building extrusion
│   ├── planning.py                         # Ground pad search & overlapping convex corridor builder
│   ├── solvers.py                          # Per-drone convex QP formulation (CVXPY / Clarabel / OSQP)
│   ├── descent.py                          # From-scratch log-barrier solver (Newton & gradient descent)
│   ├── scp.py                              # Coordinated SCP solver with hyperplane cuts & launch retiming
│   ├── verification.py                     # Exact continuous-time quartic closest-approach verifier
│   ├── experiments.py                      # Automated sweep runner and Price-of-Realism aggregator
│   ├── viewer.py, visualization.py         # Local HTTP server and standalone 3D HTML/PNG plotters
│   └── overhead.py                         # Two-drone overhead regression baseline
└── tests/                    # 39 pytest unit/integration tests and Node.js viewer UI test suite
```

---

## 7. Documentation & Data Attribution

- **Phase Reports:** [Implementation Plan](docs/implementation-plan.md) · [Phase 5 Results](docs/phase5-results.md) · [Phase 5 Notes](docs/phase5-status.md) · [Phase 4 Coordinated SCP](docs/phase4-status.md) · [Phase 3 Corridors & Editor](docs/phase3-status.md) · [Phase 2 Independent QP](docs/phase2-status.md) · [Phase 1 Data Inspection](docs/phase1-status.md)
- **Data Policy & Licensing:** Map building geometries © OpenStreetMap contributors, available under the Open Database License (ODbL). Delivery depot and dropoff coordinates are derived from the Amazon Last-Mile Routing Research Challenge dataset, licensed under CC BY-NC 4.0 for non-commercial academic research only. See [Data Policy](data/README.md) for full provenance and checksum details.