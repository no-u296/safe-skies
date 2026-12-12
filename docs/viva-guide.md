# Viva guide: Safe Skies

Use [the project report](../PROJECT_REPORT.md) for full derivations and benchmark
provenance, [the board formulation](board-formulation.md) for equations, and
[the viewer guide](viewer.md) for the demonstration.

## The project in two minutes

We assign one delivery stop to each drone and optimize its motion from a nearby depot
pad to a delivery pad. Coordinates come from Amazon truck routes; the city obstacles
come from OpenStreetMap. These are real locations, with illustrative drone dynamics.
There are 9,164 routes in the local merge and 1,510 buildings in the main scenario:
728 explicit height tags, 591 levels-derived heights, and 191 unknown heights.
Explicit tags are recorded values, not independently validated measurements.

The easy problem independently minimizes squared acceleration for each drone inside
fixed convex corridors. All physical/corridor constraints pass, but two trajectories
approach within 1.95 m against a 10 m requirement. The hard problem couples drones
through pairwise separation and uses SCP with corridor retiming. Its coordinated
trajectory passes continuous verification: J = 88.825898, compared with J = 88.804168
for the independent problem using the selected timing. Coordination costs +0.024469%.

The original-timing independent cost is 89.124611. Comparing against that number gives
−0.335%, because changing the heuristic schedule alone improves the baseline. Always
name the timing when quoting the price of realism.

## Mathematical questions

| Question | Answer |
| --- | --- |
| What is optimized? | Positions, velocities, and piecewise-constant accelerations; after eliminating dynamics/endpoints, 714 acceleration coordinates per drone. |
| What is the objective? | J = Δt ΣᵢΣₖ ‖aᵢ[k]‖², in m²/s³. It is control effort, not calibrated battery energy. |
| Why a convex QP? | The objective is strictly convex in accelerations; the dynamics and fixed-corridor constraints are affine. Positions/velocities are determined by accelerations. |
| Why not an LP? | The objective is quadratic. An absolute-acceleration objective could be modeled as an LP, but is not implemented. |
| Why component limits? | Box bounds keep a QP. A 10 m/s bound per component permits a Euclidean speed up to 10√3 m/s. |
| Why is separation non-convex? | The outside of a distance ball is non-convex: two opposite feasible displacements can have an infeasible midpoint. |
| Why do safe cells certify continuous motion? | A quadratic Bézier arc lies in the convex hull of its three control points. All three are constrained to the same certified convex prism. |
| Why do knot samples not suffice? | A curved arc can leave a cell or collide between two safe knots. |
| What does the verifier solve? | Squared relative distance is quartic; stationary points are real roots of its cubic derivative. It evaluates these and both endpoints on each interval. |

## Algorithms and guarantees

Clarabel through CVXPY supplies the reference QP. The custom solvers in `descent.py`
eliminate dynamics, write a = a₀ + Nz to satisfy endpoint equations, and solve the
remaining inequalities Gz ≤ h. Phase I is a SciPy/HiGHS LP maximizing minimum normalized
slack. Failure means no strictly feasible start was found; a feasible set with empty
interior can still exist.

The barrier objective is Fₜ = tJ − Σ log(h − Gz). Newton solves H d = −∇Fₜ and uses
backtracking; gradient descent uses −∇Fₜ; cyclic coordinate descent uses one damped
coordinate Newton update at a time. The m/t gap bound applies at an exactly centered
point. Iteration-limited first-order results do not inherit that optimality guarantee.
Equality-constrained Newton instead retains accelerations and solves the KKT system.
The active-set solver is retained and tested on small cases.

Newton matched the reference closely in both historical and audit runs. Historical
three-drone counts were 179 Newton steps versus 29,154 budget-limited gradient steps;
the audit Newton count was 181. The barrier Hessian becomes severely ill-conditioned.
Newton handles that curvature much better, but its finite-precision linear solves are
still affected by conditioning.

KKT conditions are primal feasibility, nonnegative inequality multipliers,
complementarity, and stationarity. Exact KKT conditions suffice for a convex optimum.
`verification.kkt_certificate` reports numerical residuals and a complementarity gap;
its `certified` field is a tolerance-based diagnostic. With nonzero stationarity
residual, complementarity alone is not a rigorous suboptimality bound. Use the separate
trajectory verifier for dynamics/position/velocity validity.

SCP solves joint convex QPs with unit-direction cuts nᵀ(pᵢ − pⱼ) + s ≥ D, s ≥ 0.
Because nᵀd ≤ ‖d‖, zero slack implies separation at each sampled time. Penalized slack
restores separation feasibility while trust regions limit changes. Accepted steps use
actual/predicted merit decrease; exact continuous checks add violating sample times.
The final trajectory must pass the verifier. Neither convergence nor local/global
optimality is guaranteed for all inputs.

Retiming adds intervals to a takeoff cell and removes them from long transit cells,
keeping geometry, horizon, and at least six intervals per cell. A reported 16 s delay
means 16 extra seconds allocated to that cell; it does not force 16 s of stationary
waiting. The search is a heuristic; a failed candidate is not an infeasibility proof.

## Implementation walkthrough

| Stage | Functions/files to open |
| --- | --- |
| Routes and metric coordinates | `data.load_routes`, `local_frame`, `route_candidate` |
| Footprint reconstruction and height provenance | `geometry.reconstruct_buildings`, `building_height` |
| Pads, guides, cells and schedule | `planning.choose_pad`, `visibility_path`, `prism`, `certify_cell`, `prepare_corridor_scenario` |
| Shared QP | `solvers.build_drone_qp`, `control_effort`, `solve_independent` |
| Course algorithms | `descent.ReducedProblem`, `solve_barrier`, `solve_barrier_kkt`, `solve_active_set` |
| Coordination | `scp.JointProblem`, `solve_scp`, `coordinate`; `planning.retime_launch` |
| Verification | `verification.verify`, `closest_approach`, `kkt_certificate` |
| Run bundles and cost comparison | `experiments.run_coordinated_experiment`, `price_of_realism` |
| Viewer | `viewer.Editor`, `ResultCache`, `serve`; `web/app.js` |

## Interpretation and limitations

Historical sweeps show +2.60% coordination effort for five drones. With pads fixed
20 m apart, prices rise from 0% at 5 m separation to +14.79% at 20 m. Moving pads with
D changes geometry as well as separation, so it is a confounded comparison.
Higher altitude lanes clear more roofs and change guide paths; their cheaper result
is not a comparison on identical corridors. Unknown heights 10/20/30 m produce the
same tested plans, while the tested 4 m setting changes them substantially. This is
sensitivity evidence, not a guarantee about unmeasured real heights.

Speed and separation multipliers are local sensitivities, not predictions for arbitrary
parameter changes. In particular, the separation estimate is from a convex linearized
subproblem; SCP did not produce a feasible forward finite difference at D + 0.25 m
under the saved timing.

Scope excludes wind, terrain, calibrated power, vehicle attitude, moving obstacles,
flight permissions, and assignment/routing decisions. Nearby free-ground pads and
terrace accessibility are assumptions. The code demonstrates verified feasibility
under a model, not a real flight approval.

## Practice

From an activated environment at the repository root:

```bash
python scripts/solve_corridors.py
python scripts/solve_coordinated.py
python scripts/compare_easy_methods.py --synthetic
python scripts/viewer.py
```

Inspect `data/processed/dla5-urban-n3/instance.json`, its candidate audit, and the
saved `metrics.json`/`verification.json`. In the viewer compare the independent and
coordinated modes and explain both feasibility and the matching-timing baseline.
Prepare caches on the demo machine; generated results are not included in Git.
