# Phase 5: course methods for the easy problem, and N = 5

Implemented in November 2026. This closes the two items `phase4-status.md` listed as open:
the barrier / gradient / Newton comparison for the easy problem, and the five-drone case.

## What was built

| Piece | Where |
| --- | --- |
| Reduced problem, Phase I, barrier method, gradient descent, Newton | `src/safe_skies/descent.py` |
| Comparison driver (QP vs Newton vs gradient, verification, plot) | `scripts/compare_easy_methods.py` |
| Tests | `tests/test_descent.py` |
| N = 5 instance builder and config | `scripts/prepare_corridor_instance.py --n 5`, `configs/dla5-urban-n5.json` |
| N = 5 experiment case | `scripts/run_experiments.py --include-n5` |

The earlier `descent.py` was a placeholder: it ran gradient descent on the effort alone,
ignored the dynamics, limits and corridors, and then overwrote the final position with the
goal. It was replaced rather than extended, and the comparison script that used it was rewritten.

## Formulation

The problem solved is exactly the per-drone QP of `solvers.build_drone_qp`: exact
double-integrator dynamics, rest-to-rest endpoints, per-axis speed and acceleration limits,
and each interval's three quadratic Bezier control points inside its assigned convex prism
(so a feasible point certifies the whole arc, not only the knots). The same code handles the
fixed overhead box used by the regression scenario.

1. **Eliminate the dynamics.** With a ∈ ℝ^{3T} flattened step-major,
   v_k = Δt Σ_{i<k} a_i and p_k = p_0 + Σ_{i<k} Δt² (k − i − ½) a_i, exactly.
2. **Eliminate the endpoint equalities.** v_T = 0 and p_T = goal are six linear equalities
   E a = e. Write a = a₀ + N z with a₀ the minimum-norm solution and N an orthonormal
   null-space basis. Because a₀ ⟂ N, J(z) = Δt (‖a₀‖² + ‖z‖²): the Hessian is 2Δt·I.
3. **Inequalities** become G z ≤ h. Rows are normalized (this changes the barrier only by a
   constant). Rows that do not depend on z, such as the ground-pad altitude at a fixed
   endpoint, are checked and dropped, because a constant row sitting exactly on its boundary
   would make log(0) of the barrier.
4. **Phase I.** A strictly feasible start comes from maximizing the smallest normalized row
   slack, a Chebyshev-center LP solved with SciPy's HiGHS. If no interior exists the solver
   reports `no_interior` and returns no trajectory.
5. **Barrier method.** Minimize t·J(z) − Σ log(h − G z), then t ← μ t (μ = 10). At a
   centered point J − J* ≤ m/t, so the stop rule is a duality-gap bound
   (default m/t ≤ 1e-5 · max(1, J)). Centering uses either

   - **Newton**, with backtracking line search that keeps the iterate interior, stopping on
     the Newton decrement; or
   - **gradient descent**, with an adaptive step plus the same interior-preserving Armijo
     backtracking, stopping on a relative gradient norm or an iteration budget.

Statuses are honest: `optimal` only if every centering step converged and the gap bound is
met; otherwise `iteration_limit`. A budget-limited result is still strictly feasible and is
still verified, but is not claimed to be near-optimal (its gap to the QP is reported).

Since added in Phase 6 (`phase6-status.md`): cyclic coordinate descent, a Wolfe line search,
pure Newton and equality-constrained Newton on the KKT system, and a KKT optimality
certificate. Still not implemented: steepest descent in other norms. Phase I uses an LP
solver rather than a hand-written barrier Phase I.

## Validation done during development

SciPy-only checks (the development sandbox had no CVXPY), using SLSQP over the accelerations
with the dynamics simulated step by step as an independent reference that shares no matrices
with the reduction:

| Case | Newton vs reference | Notes |
| --- | --- | --- |
| Unconstrained rest-to-rest | matches the analytic discrete minimum 12·100/(10·99) (10 m in 10 s) | both methods |
| Acceleration limit active | relative gap ≈ 1e-7 | 32 Newton iterations |
| Speed limit active | relative gap ≈ 5e-8 | 40 Newton iterations |
| Acceleration + speed + altitude band active | relative gap ≈ 2e-7 | 33 Newton iterations |
| Two-cell chain, ground start and goal | relative gap ≈ 1.3e-7 | constant boundary rows dropped |
| Infeasible limits | `no_interior`, no trajectory | never a fabricated path |

Gradient descent reaches the same objectives on the small cases but needs 12,000–26,000
iterations against Newton's 30–40, and reports `iteration_limit`.

Scale check on a **synthetic** 10-cell, 1.5 km chain (T = 240, 714 variables, 7,170 rows;
this is not the DLA5 scenario): Newton converged in 52 iterations over 9 barrier stages
(about 12 s, J = 9.9554). Gradient descent with a 5,000-iteration stage budget used 25,103
iterations (about 134 s) and stopped at J = 24.28, far from optimal. This is the expected
behavior: the barrier problem is badly conditioned, which is what second-order information
fixes. Expect minutes rather than seconds for gradient descent on the real scenario.

## Run

```bash
python -m pytest -q tests/test_descent.py        # new tests, seconds
python scripts/compare_easy_methods.py --synthetic   # small self-contained case, seconds
python scripts/compare_easy_methods.py               # main scenario, all 3 drones
python scripts/compare_easy_methods.py --drones 1    # first drone only
```

Options: `--gradient-iterations N` (per barrier stage, default 2000), `--skip-gradient`,
`--overrides` (height overrides, as in the other scripts). Output goes to
`outputs/methods/<instance>/`: `comparison.json`, `traces.npz` and `convergence.png`
(objective gap against cumulative iterations with the barrier stages marked, and a bar chart
of total iterations). Every barrier trajectory is passed through `verification.verify`.

**Real-scenario results are generated, not typed.** Run
`python scripts/compare_easy_methods.py --write-doc docs/phase5-results.md` (or
`bash scripts/run_all.sh`, which does this and everything else). The measured table is written
to `docs/phase5-results.md`; until that file exists in the repo, no real-scenario numbers are claimed.

## N = 5

```bash
python scripts/prepare_corridor_instance.py --n 5     # writes data/processed/dla5-urban-n5/
python scripts/run_experiments.py --include-n5        # adds case "n5" to the sweep
```

The builder uses the same ranking and 150 m spacing rule as N = 3, so the first three stops
of `dla5-urban-n5` are the tracked `dla5-urban-n3` stops (nested stop sets). `--n 3` rebuilds
the existing instance unchanged. The N = 5 case uses `configs/dla5-urban-n5.json`, identical
to the main config except for the instance ID. Five drones need five separated pads and may
need longer launch-delay chains: if SCP or re-timing fails the summary records
`status: failed` with the reason instead of hiding it.

**Measured result (16 November 2026, Python 3.14, full pipeline):** verified jointly feasible.

| Measurement | Value |
| --- | --- |
| Independent J (original timing) | 165.7215 m²/s³; pair minima as low as 0.45 m |
| Selected timing | drone 1 +16 s, then drone 2 +4 s (two greedy rounds) |
| Independent J, same timing | 181.7314 |
| Coordinated J | 186.4604; all 10 pairs ≥ 10 m |
| Price of realism (same timing) | **+2.60 %** |
| Against original-timing baseline | +12.5 % |
| Wall time | 558 s (about 9 min) after the Phase 6 speedups; about 15 min before (launch-delay search dominates) |

Unlike N = 3, re-timing alone raises the independent cost here (165.7 → 181.7): with five
drones the cheap delays are used up and the remaining ones push drones off their best cell
timing.

## Limits

- The barrier solvers handle the same fixed-corridor easy problem only; they do not do SCP.
- Dense linear algebra: a Newton iteration on the main scenario forms a ~714×714 Hessian from
  a ~7,000-row constraint matrix; fine for this size, not for much longer horizons.
- Gradient descent timing depends heavily on the iteration budget; compare objective gaps,
  not only iteration counts.
