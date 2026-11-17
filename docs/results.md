# Results

Back to the [README](../README.md). The formulation is in [formulation.md](formulation.md).
Every number here is produced by a script (see the README's reproduction commands);
the per-phase notes in this folder give the details behind each one.

## Main urban scenario (`dla5-urban-n3`: $N = 3$, $T = 240\text{ s}$, $K = 240$, 1,510 buildings)

Three drones deliver packages from distinct free-ground depot pads to real dropoffs (`LY` at `1.64 km`, `HT` at `1.09 km`, and `EN` at `1.56 km`):

| Formulation / Method | Total Effort $J$ ($\text{m}^2/\text{s}^3$) | Pairwise Minima (m) | Continuous Verification | Wall Time | Key Outcome |
| :--- | :---: | :---: | :---: | :---: | :--- |
| **Independent QP (Clarabel)** | `89.1246` | `9.285`, `1.946`, `18.152` | **Infeasible** (`< 10.0 m`) | `~0.4 s` | Drones 1 & 3 pass within `1.95 m` near the depot |
| **Independent QP, same timing** | `88.8042` | `9.285`, `8.717`, `10.643` | **Infeasible** | `~0.4 s` | Baseline with drone 3 launching 16 s later (the coordinated run's timing) |
| **Coordinated SCP (Clarabel)** | `88.8259` | `10.000`, `10.000`, `11.389` | **Verified Feasible** | `~50 s` | Drone 3 delayed by `16 s`; **Price of Realism: +0.0245%** |

## Easy-problem solver comparison ([phase5-results.md](phase5-results.md))

Comparing commercial/open-source interior-point solvers against custom course implementations on the exact same `dla5-urban-n3` independent QP:

| Method | Total Effort $J$ ($\text{m}^2/\text{s}^3$) | Optimality Gap vs. Clarabel | Total Iterations | Wall Time | Status | KKT Certificate |
| :--- | :---: | :---: | :---: | :---: | :--- | :---: |
| **QP (Clarabel Reference)** | `89.1246` | `0.0000%` | `73` | `0.4 s` | `optimal` (reference) | certified (5.8e-10) |
| **Log-Barrier + Newton** | `89.1246` | `0.0000%` | `179` | `17.8 s` | `optimal` (passes continuous verifier) | certified (4.5e-05) |
| **Log-Barrier + Gradient Descent** | `1325.0156` | `+1386.7%` | `29,154` | `201.4 s` | `iteration_limit` (budget exhausted) | fails (0.99) |

*Key Insight:* Second-order curvature information (Newton's method) converges quadratically to the exact global optimum (`0.0000%` gap) in 179 iterations, whereas first-order gradient descent exhausts its iteration budget far from the optimum. Measured cause: the barrier Hessian's condition number grows from $3.1\times10^{5}$ to $5.1\times10^{11}$ along the central path (real drone 1, [Phase 6](phase6-status.md)), and gradient descent's rate degrades with conditioning while Newton's does not.

Measured on Linux, Python 3.14, 16 November 2026 ([phase5-results.md](phase5-results.md)). Budget-limited gradient descent on this badly conditioned barrier problem is sensitive to floating-point details, so its J and iteration count vary between machines (an earlier Windows run gave 1293.9 / 26,354); the conclusion does not.

## Course-method analyses, certificates and sensitivities ([phase6-status.md](phase6-status.md))

- **KKT optimality certificate** (`verification.kkt_certificate`): primal/dual feasibility, complementary slackness and stationarity checked independently of any solver. All three Clarabel QPs pass (relative stationarity ~1e-10, duality gap ~1e-9·J; only 42 / 116 / 83 of 7,170 rows are tight at the optimum); budget-limited gradient descent fails stationarity.
- **Equality-constrained Newton on the KKT system** (`descent.solve_barrier_kkt`) reproduces the null-space Newton iterates (60 iterations on drone 1, J equal to 1e-8); an infeasible start drives the equality residual to below 1e-12.
- **Barrier method:** suboptimality stays below m/t along the central path; total Newton iterations vs μ = 2/5/10/50/100: 108/65/**60**/63/66 (textbook trade-off). Phase I reports no interior point on a 180 s horizon.
- **First-order methods** (synthetic case): Wolfe line search 16,825 vs Armijo 23,309 iterations; cyclic coordinate descent 22,166 sweeps; Newton 43.
- **Shadow prices (duality):** dJ/dv_max = −1.92 m²/s³ per m/s (finite difference −2.00); the acceleration limit never binds (zero multipliers). Separation: **dJ/dD_safe = 0.043 m²/s³ per metre** (backward finite difference 0.037).

## Parameter sweeps (`outputs/experiments/summary.csv`)

Full per-case table with both baselines: [phase6-status.md §8](phase6-status.md#8-sweep-results).

| Sweep Case | Parameters | Status | $J_{\text{indep}}$ (same timing) | $J_{\text{coord}}$ | Price of Realism | Min Sep (m) | Physical Interpretation |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :--- |
| `n2` | $N=2, D_{\text{safe}}=10\text{ m}, T=240\text{ s}$ | Verified | `71.4756` | `71.4838` | `+0.0113%` | `10.000` | Minor spatial nudge resolves near-miss (`9.29 m`) |
| `n3` | $N=3, D_{\text{safe}}=10\text{ m}, T=240\text{ s}$ | Verified | `88.8042` | `88.8259` | `+0.0245%` | `10.000` | `16 s` launch delay resolves shared corridor conflict |
| `dsafe-5` | $N=3, D_{\text{safe}}=5\text{ m}, T=240\text{ s}$ | Verified | `89.7710` | `89.7994` | `+0.0316%` | `5.000` | Spatial separation achieved without launch delay |
| `dsafe-15` | $N=3, D_{\text{safe}}=15\text{ m}, T=240\text{ s}$ | Verified | `88.6780` | `88.6780` | `0.0000%` | `15.307` | Corridor geometry already separates paths by `>15 m` |
| `dsafe-20` | $N=3, D_{\text{safe}}=20\text{ m}, T=240\text{ s}$ | Verified | `90.5269` | `103.9156` | **`+14.7898%`** | `20.000` | Wide lateral maneuvers inside corridors raise effort |
| `horizon-180` | $N=3, D_{\text{safe}}=10\text{ m}, T=180\text{ s}$ | Infeasible | — | — | — | — | Violates $v_{\max} = 10\text{ m/s}$ / $u_{\max} = 3\text{ m/s}^2$ limits |
| `horizon-210` | $N=3, D_{\text{safe}}=10\text{ m}, T=210\text{ s}$ | Infeasible | — | — | — | — | Insufficient time for 1.64 km route under box limits |
| `horizon-270` | $N=3, D_{\text{safe}}=10\text{ m}, T=270\text{ s}$ | Verified | `59.7844` | `59.9510` | `+0.2787%` | `10.000` | Slower cruise reduces control effort by ~32% |
| `horizon-300` | $N=3, D_{\text{safe}}=10\text{ m}, T=300\text{ s}$ | Verified | `41.8928` | `44.1258` | `+5.3302%` | `10.000` | Lowest total effort; spatial detour adds `+5.33%` |
| `dsafe-5/10/15/20-pads20` | $N=3$, pads fixed 20 m apart, $T=240\text{ s}$ | Verified | `90.5269` | `90.5269` / `90.5296` / `92.0192` / `103.9156` | `0%` / `+0.003%` / `+1.65%` / **`+14.79%`** | `≥ D` | Identical baseline for every $D_{\text{safe}}$: the clean separation curve |
| `free-altitude-8-30` | Shared band 8–30 m (same floor, guides and timing as 8–12 m) | Verified | `87.5896` | `87.7403` | `+0.172%` | `10.000` | Conflict resolved vertically, no launch delay; 1.2% cheaper than the narrow band |
| `lanes-10-24-38` | Fixed altitude lanes per drone | Verified | `36.4769` | `36.5062` | `+0.080%` | `10.000` | Higher lanes clear roofs: much straighter routes |
| `unknown-height-4` | 191 unknown heights at 4 m (main: 20 m) | Verified | `39.0571` | `39.3971` | `+0.870%` | `10.000` | Overflown below ~6 m; 10, 20 and 30 m give identical results |
| `n5` | $N=5, D_{\text{safe}}=10\text{ m}, T=240\text{ s}$ | Verified | `181.7314` | `186.4604` | `+2.602%` | `10.000` | Delays 16 s and 4 s; 558 s run |

- **Five-Drone Case (`dla5-urban-n5`, stops `LY`, `HT`, `EN`, `QS`, `SW`; first three are the N=3 stops):** verified jointly feasible, all 10 pairs ≥ 10 m (independent minima as low as 0.45 m). Launch delays 16 s (drone 1) and 4 s (drone 2). J: 165.72 independent → 181.73 independent with the same timing → 186.46 coordinated; **price of realism +2.60 %** (+12.5 % against the original-timing baseline). Run time 558 s, about 9 min (`run_experiments.py --include-n5`).
