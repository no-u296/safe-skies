# Results

Back to the [README](../README.md). The formulation is in [formulation.md](formulation.md).
Tables below retain the November 2026 benchmark measurements. The main objectives
were reproduced in the December audit; the full sweeps and budget-limited gradient
run were not rerun. See [the project report](../PROJECT_REPORT.md) for audit results
and measurement conditions. Timings are machine-dependent.

## Main urban scenario (`dla5-urban-n3`: $N = 3$, $T = 240\text{ s}$, $K = 240$, 1,510 buildings)

Three drones deliver packages from distinct free-ground depot pads to real dropoffs (`LY` at `1.64 km`, `HT` at `1.09 km`, and `EN` at `1.56 km`):

| Formulation / Method | Total Effort $J$ ($\text{m}^2/\text{s}^3$) | Pairwise Minima (m) | Continuous Verification | Wall Time | Key Outcome |
| :--- | :---: | :---: | :---: | :---: | :--- |
| **Independent QP (Clarabel)** | `89.1246` | `9.285`, `1.946`, `18.152` | **Infeasible** (`< 10.0 m`) | `~0.4 s` | Drones 1 & 3 pass within `1.95 m` near the depot |
| **Independent QP, same timing** | `88.8042` | `9.285`, `8.717`, `10.643` | **Infeasible** | `~0.4 s` | Baseline with drone 3 launching 16 s later (the coordinated run's timing) |
| **Coordinated SCP (Clarabel)** | `88.8259` | `10.000`, `10.000`, `11.389` | **Verified Feasible** | `~50 s` | Drone 3 delayed by `16 s`; **Price of Realism: +0.0245%** |

## Easy-problem solver comparison ([phase5-results.md](phase5-results.md))

Comparing the open-source Clarabel solver against custom course implementations on the exact same `dla5-urban-n3` independent QP:

| Method | Total Effort $J$ ($\text{m}^2/\text{s}^3$) | Optimality Gap vs. Clarabel | Total Iterations | Wall Time | Status | KKT Certificate |
| :--- | :---: | :---: | :---: | :---: | :--- | :---: |
| **QP (Clarabel Reference)** | `89.1246` | `0.0000%` | `73` | `0.4 s` | `optimal` (reference) | certified (5.8e-10) |
| **Log-Barrier + Newton** | `89.1246` | `0.0000%` | `179` | `17.8 s` | `optimal` (passes continuous verifier) | certified (4.5e-05) |
| **Log-Barrier + Gradient Descent** | `1325.0156` | `+1386.7%` | `29,154` | `285.9 s` | `iteration_limit` (budget exhausted) | fails (0.99) |

Newton closely matches Clarabel while budget-limited gradient descent remains far from
the optimum. Local quadratic convergence of Newton requires standard regularity and
accurate linear solves; the measured barrier Hessian becomes severely ill-conditioned
(about 3.1e5 to 5.1e11 on real drone 1). The audit used 181 Newton steps; the historical
run used 179. Both pass numerical KKT checks. Timing and first-order iteration counts
can change with numerical libraries and hardware.

## Course-method analyses and sensitivities

- [Real Newton analysis](phase6-results.md): reduced and KKT-system Newton agree
  numerically; the infeasible-start equality residual falls below 1e-12.
- [Synthetic methods](phase6-results-synthetic.md): gradient Armijo/Wolfe and coordinate
  descent exhaust their budgets; Newton converges in 43 iterations in that run.
- [Shadow prices](phase6-shadow-prices.md): speed sensitivity −1.92 (finite difference
  −2.00); separation sensitivity estimate 0.043 per metre (backward difference 0.037).
  Separation prices describe a local linearized subproblem, not a guaranteed derivative
  of the globally optimized non-convex problem.
- Exact KKT conditions certify convex optima. The implementation checks finite numerical
  tolerances; its complementarity gap alone is not a rigorous error bound with nonzero
  stationarity residual. The barrier m/t bound requires successful centering.
- Phase I reporting `no_interior` means it did not find a strictly feasible start; this
  alone does not distinguish infeasibility from a feasible set with empty interior.

## Parameter sweeps (`outputs/experiments/summary.csv`)

Full per-case table with both baselines: [PROJECT_REPORT.md](../PROJECT_REPORT.md#historical-parameter-sweeps).

| Sweep Case | Parameters | Status | $J_{\text{indep}}$ (same timing) | $J_{\text{coord}}$ | Price of Realism | Min Sep (m) | Physical Interpretation |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :--- |
| `n2` | $N=2, D_{\text{safe}}=10\text{ m}, T=240\text{ s}$ | Verified | `71.4756` | `71.4838` | `+0.0113%` | `10.000` | Minor spatial nudge resolves near-miss (`9.29 m`) |
| `n3` | $N=3, D_{\text{safe}}=10\text{ m}, T=240\text{ s}$ | Verified | `88.8042` | `88.8259` | `+0.0245%` | `10.000` | `16 s` launch delay resolves shared corridor conflict |
| `dsafe-5` | $N=3, D_{\text{safe}}=5\text{ m}, T=240\text{ s}$ | Verified | `89.7710` | `89.7994` | `+0.0316%` | `5.000` | Spatial separation achieved without launch delay |
| `dsafe-15` | $N=3, D_{\text{safe}}=15\text{ m}, T=240\text{ s}$ | Verified | `88.6780` | `88.6780` | `0.0000%` | `15.307` | Corridor geometry already separates paths by `>15 m` |
| `dsafe-20` | $N=3, D_{\text{safe}}=20\text{ m}, T=240\text{ s}$ | Verified | `90.5269` | `103.9156` | **`+14.7898%`** | `20.000` | Coordination under the larger requirement raises effort |
| `horizon-180` | $N=3, D_{\text{safe}}=10\text{ m}, T=180\text{ s}$ | Infeasible | — | — | — | — | Independent fixed-corridor QP reported infeasible |
| `horizon-210` | $N=3, D_{\text{safe}}=10\text{ m}, T=210\text{ s}$ | Infeasible | — | — | — | — | Independent fixed-corridor QP reported infeasible |
| `horizon-270` | $N=3, D_{\text{safe}}=10\text{ m}, T=270\text{ s}$ | Verified | `59.7844` | `59.9510` | `+0.2787%` | `10.000` | Slower cruise reduces control effort by ~32% |
| `horizon-300` | $N=3, D_{\text{safe}}=10\text{ m}, T=300\text{ s}$ | Verified | `41.8928` | `44.1258` | `+5.3302%` | `10.000` | Lowest total effort; spatial detour adds `+5.33%` |
| `dsafe-5/10/15/20-pads20` | $N=3$, pads fixed 20 m apart, $T=240\text{ s}$ | Verified | `90.5269` | `90.5269` / `90.5296` / `92.0192` / `103.9156` | `0%` / `+0.003%` / `+1.65%` / **`+14.79%`** | `≥ D` | Identical baseline for every $D_{\text{safe}}$: the clean separation curve |
| `free-altitude-8-30` | Shared band 8–30 m (same floor, guides and timing as 8–12 m) | Verified | `87.5896` | `87.7403` | `+0.172%` | `10.000` | Conflict resolved vertically, no launch delay; 1.2% cheaper than the narrow band |
| `lanes-10-24-38` | Fixed altitude lanes per drone | Verified | `36.4769` | `36.5062` | `+0.080%` | `10.000` | Higher lanes clear roofs: much straighter routes |
| `unknown-height-4` | 191 unknown heights at 4 m (main: 20 m) | Verified | `39.0571` | `39.3971` | `+0.870%` | `10.000` | 4 m unknown roofs can be overflown; tested 10/20/30 m settings agree |
| `n5` | $N=5, D_{\text{safe}}=10\text{ m}, T=240\text{ s}$ | Verified | `181.7314` | `186.4604` | `+2.602%` | `10.000` | Delays 16 s and 4 s; 558 s run |

- **Five-Drone Case (`dla5-urban-n5`, stops `LY`, `HT`, `EN`, `QS`, `SW`; first three are the N=3 stops):** verified jointly feasible, all 10 pairs ≥ 10 m (independent minima as low as 0.45 m). Launch delays 16 s (drone 1) and 4 s (drone 2). J: 165.72 independent → 181.73 independent with the same timing → 186.46 coordinated; **price of realism +2.60 %** (+12.5 % against the original-timing baseline). Run time 558 s, about 9 min (`run_experiments.py --include-n5`).
