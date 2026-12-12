# Safe Skies: project report

**Trajectory Optimization for Collision-Free Multi-Drone Delivery**

**Course:** Optimization Methods

**Authors:** Surya Kiran Basava, Amogh Gurudatta, Varshini Praveen, Varshini Balaji

**Date:** 13 December 2026

## Abstract

Safe Skies plans continuous 3D trajectories for a fixed assignment of delivery drones
to real customer coordinates. The environment combines Amazon Last Mile Routing
Research Challenge locations with cached OpenStreetMap building footprints. The easy
problem independently minimizes squared acceleration within precomputed convex
corridors. The hard problem adds non-convex pairwise separation and uses sequential
convex programming (SCP), continuous-time constraint refinement, and a heuristic
search over corridor schedules. Separate numerical checks verify the exported motion.

In the main three-drone, 240 s scenario, independent plans approach within 1.946 m.
The coordinated plan satisfies a 10 m separation requirement within the configured
1e-4 tolerance. Its effort is 88.825898 m²/s³, versus 88.804168 for independent plans
using the same schedule: a **+0.024469% price of realism**. Five-drone experiments report +2.60%; fixed-pad separation sweeps reach +14.79%
at 20 m. The results demonstrate the difference between individually optimal flight
plans and jointly feasible trajectories, while quantifying the extra control effort
required by coordination.

## Optimization problem and scope

Each drone serves one preassigned dropoff from a distinct pad near a common depot.
The planner chooses positions, velocities, and accelerations over a fixed horizon.
It minimizes control effort while satisfying dynamics, boundary conditions, component
limits, and continuous containment inside certified obstacle-free cells. Coordination
adds a minimum distance between every pair at all times.

Route assignment, vehicle routing, package scheduling, and minimum-time optimization
are outside the implementation. Ground is flat and drones are point masses. The
objective measures squared acceleration, not a calibrated electrical-energy model.
Vehicle parameters, clearances, and surface access are explicit scenario assumptions.

The distinction between easy and hard problems isolates the extra effort of
coordination. Both must use identical endpoints, horizon, limits, geometry, and
cell-to-interval assignments when comparing their objectives. Changing schedules
requires recomputing the independent baseline.

## Dataset sources and preparation

### Amazon delivery locations

The [AWS dataset registry](https://registry.opendata.aws/amazon-last-mile-challenges/)
describes 9,184 historical truck routes from 2018, with anonymized identifiers and
obfuscated locations. It lists 6,112 training and 3,072 evaluation routes. The local
archive contains **6,112 + 3,052 = 9,164 unique routes**; the reason for the missing
20 evaluation routes is unresolved. The code does not invent missing records.

The project uses route/stop IDs, station codes, latitude, longitude, and stop type
(`Station` or `Dropoff`). Package records, road travel times, sequences, and route
scores are not optimization inputs. This is a location-based drone experiment derived
from truck data, not observed drone operations. No learning/training split is used
by the optimization algorithms.

The tracked archive is `data/raw/amazon/merged_route_data.json.gz`. Its SHA-256 is:

```text
9e566c92697676d301048cfa3eac13255bc8a124d1ac885f68f523cb637ea33b
```

The manifest records each source checksum, route count, and merged checksum.
`scripts/import_amazon.py` validates the supplied training/evaluation route structures,
rejects overlapping route IDs, and produces a merged archive with deterministic gzip
metadata. The optimization pipeline uses this archive and the processed instances.

Dataset citation: Merchán et al. (2022), *2021 Amazon Last Mile Routing Research
Challenge: Data Set*, Transportation Science,
[DOI: 10.1287/trsc.2022.1173](https://doi.org/10.1287/trsc.2022.1173).
The source is licensed under CC BY-NC 4.0; retain attribution and observe its terms.

### OpenStreetMap obstacles

Building footprints come from cached Overpass responses using a bounding-box query
for `nwr["building"]`, including geometry. The expanded DLA5 box is
`33.932, -117.307, 33.952, -117.282` (south, west, north, east).
Its 1,511 raw elements yield **1,510 polygonal footprints**; one point-only building
has no usable footprint and is reported as an issue. The stored summary records no
geometry repairs in this extract.

| Height source | Count | Modeling treatment |
| --- | ---: | --- |
| Valid explicit height tag | 728 | Preserve recorded value |
| Levels-derived height | 591 | Positive `building:levels` × 3 m |
| Unknown | 191 | Preserve null in source geometry; default to 20 m in modeled runs |

A height tag is not an independently validated survey measurement. The reconstruction
handles polygon/multipolygon geometry, relation members and courtyard holes, validates
rings, and reports unsupported/incomplete records. It suppresses member ways already
represented by a reconstructed relation.

The expanded cache was retrieved on 7 November 2026. Its SHA-256 is:

```text
0fd6297767365cbde28acd1042acb76135a7eb5fcb1430a037b69231fbbc469c
```

A separate small-instance cache contains 65 raw elements and 64 footprints (27
explicit heights, 37 unknown). Its SHA-256 is:

```text
ced92521ff8a0099b5ecf751bbd1ff28d3bd3364f06cce48b69d59dd666e87e2
```

The query files, retrieval manifests, and SHA-256 checksums accompany the raw
responses, so experiments can use fixed inputs without a live API. New downloads may differ
because OpenStreetMap changes. Building data is © OpenStreetMap contributors and
licensed under the [Open Database License](https://www.openstreetmap.org/copyright);
redistribution obligations extend beyond displaying attribution.

### Instance selection and coordinates

All principal cases use station DLA5 near 33.94° N, 117.30° W and route
`RouteID_168613ad-a0f2-45f8-92d4-3b49af746dfc`. Coordinates are transformed from WGS84
to UTM zone 11N (EPSG:32611), then translated to put the depot at the local XY origin.
Altitude uses a flat local ground datum z = 0. Derived geometry is labeled local
metres and must not be interpreted as WGS84 GeoJSON.

The urban builder retains stops 600–1,800 m from the depot inside the cached domain
with an edge setback. It ranks candidates by descending direct-line footprint
intersections, with distance and stop-ID tie-breaks, then requires 150 m spacing.
Intersection counts describe direct XY reference lines, not optimized 3D collisions.

| Drone | Main stop | Direct distance (m) | Direct footprint intersections |
| --- | --- | ---: | ---: |
| 1 | LY | 1,640.326 | 21 |
| 2 | HT | 1,091.869 | 19 |
| 3 | EN | 1,563.352 | 17 |

The five-stop instance adds QS (1,171.065 m) and SW (1,480.901 m), keeping the first
three stops unchanged. The urban N=2 experiment takes the first two urban stops;
it differs from the small overhead regression's DD/TS stops at 299.764/335.223 m.
All three processed datasets are tracked, including N=5.

### Heights, pads, and corridor preprocessing

Unknown heights remain null in processed inputs. `planning.model_heights` creates a
modeled copy with defaults/manual overrides, rejects unknown IDs and edits to
recorded/levels-derived heights, and requires finite heights in (0, 300] m.

Pad search prefers nearby free ground, at least the required separation apart
(or a larger configured `pad_spacing_m`). It searches within 100 m, using obstacle
clearance and map boundaries. If ground search fails, a clear terrace on the
containing building can be used; its own roof has a contact exception, while other
obstacles retain margins. Neither mapped open space nor a terrace proves accessibility.
All six main-scenario endpoints are ground pads. Launch pads are about 49.49/52/52 m
from the source depot coordinate, which lies inside a warehouse footprint.

Footprints are inflated 3 m horizontally; normal vertical clearance is 2 m.
A deterministic visibility graph with A* finds an XY guide around buildings reaching
the transit band. The search area is clipped to cached map coverage and a 180 m
buffer around the direct endpoint segment. Each guide segment becomes an oriented
convex prism, half-width at most 5 m, with a takeoff and landing prism at the ends.
The default transit band is 8–12 m. Every complete cell is checked against modeled
obstacles and the map domain. No global 3D routing optimum is claimed.

At least six intervals are assigned to each cell. Remaining intervals are allocated
by guide length with deterministic rounding. This assignment is fixed before each
QP; optimizing cell choice inside the solver would introduce a discrete decision.

## Mathematical model

### Variables and exact dynamics

For drones i = 1,…,N, let T be the horizon, K the number of intervals, and
Δt = T/K. Positions and velocities lie in R³ at knots k = 0,…,K; accelerations
are constant on intervals k = 0,…,K−1:

$$
 p_i[k+1]=p_i[k]+\Delta t\,v_i[k]+\tfrac12\Delta t^2 a_i[k],
 \qquad v_i[k+1]=v_i[k]+\Delta t\,a_i[k].
$$

These equations exactly integrate the chosen piecewise-constant controls. Within an
interval, for 0 ≤ τ ≤ Δt:

$$p_i(t_k+\tau)=p_i[k]+\tau v_i[k]+\tfrac12\tau^2a_i[k].$$

Boundary states are rest-to-rest:

$$p_i[0]=s_i,\quad p_i[K]=g_i,\quad v_i[0]=v_i[K]=0.$$

Componentwise bounds are

$$\|v_i[k]\|_\infty\le v_{\max},\qquad\|a_i[k]\|_\infty\le a_{\max}.$$

They are not Euclidean norm caps: a component limit of 10 m/s permits a diagonal
speed up to 10√3 m/s. Velocity is affine within each interval, so its component
extrema occur at endpoints.

### Continuous corridor containment

The assigned cell is Cᵢ,ₘ₍ₖ₎ = {x : Aᵢ,ₘ x ≤ bᵢ,ₘ}. Require all three controls
of the quadratic Bézier representation to be in that cell:

$$
 A_{i,m(k)}c\le b_{i,m(k)},\quad
 c\in\{p_i[k],\ p_i[k]+\tfrac{\Delta t}{2}v_i[k],\ p_i[k+1]\}.
$$

The entire arc lies in the convex hull of these controls. Cell convexity plus obstacle
certification therefore ensures continuous containment. At a cell transition, the
shared knot must satisfy both cells. This is a sufficient, potentially conservative
certificate; safe endpoints alone do not guarantee safe motion.

### Easy problem: independent QPs

$$
 \min J=\sum_{i=1}^{N}J_i,
 \qquad J_i=\Delta t\sum_{k=0}^{K-1}\|a_i[k]\|_2^2,
$$

subject to dynamics, rest boundaries, component limits, and all Bézier controls in
their assigned cells. J has units m²/s³. It equals the time integral of squared
acceleration for these controls, without representing physical battery energy.

Constraints are affine/polyhedral and each drone is independent. The Hessian is
positive definite in accelerations after eliminating states and endpoint equalities;
the full state/control Hessian is only semidefinite. Feasible accelerations uniquely
determine the states, so the independent solution is unique when feasible. Clarabel
is the default CVXPY backend; OSQP is supported by configurable solver selection.

### Hard problem: continuous pairwise separation

Add

$$\|p_i(t)-p_j(t)\|_2\ge D_{\mathrm{safe}},\quad i<j,\quad t\in[0,T].$$

The feasible relative displacements are outside a ball, a non-convex set. This
couples all drones and introduces constraints over continuous time. Every drone
remains active over the entire horizon, including the takeoff/landing portions.

### Price of realism

For the selected cell schedule:

$$
 \operatorname{PoR}(\%)=100\,
 \frac{J_{\mathrm{coord}}-J_{\mathrm{independent,same\ timing}}}
      {J_{\mathrm{independent,same\ timing}}}.
$$

The denominator is guarded against near-zero values. The independent problem is a
convex relaxation of the coordinated problem for that schedule. The code also saves
a comparison against the original schedule, which can be negative because retiming
changes the baseline feasible set. This percentage is an achieved coordination
cost, not proof that the heuristic found the least possible coordination cost.

## Algorithmic methodology

### Custom convex solvers

`descent.py` first expresses position/velocity as linear responses to acceleration.
The six endpoint equations are Ea = e. With the minimum-norm particular solution
and an orthonormal null-space basis:

$$a_0=E^\top(EE^\top)^{-1}e,\quad EN=0,\quad a=a_0+Nz.$$

The reduced problem becomes

$$\min_z\ \Delta t(\|a_0\|^2+\|z\|^2),\quad Gz\le h.$$

Inequality rows are normalized. Rows constant on the endpoint-feasible subspace
are checked and removed, including fixed endpoints on cell boundaries. At K=240,
there are 720 acceleration components, six endpoint equations, 714 free coordinates,
and 7,170 retained inequalities per drone for the main scenario.

Phase I uses `scipy.optimize.linprog(method="highs")` to maximize minimum normalized
slack, with the slack variable capped at 1. A nonpositive/tiny result or LP failure
gives `no_interior` and returns no trajectory. This status alone does not prove infeasibility: a feasible set can have
empty interior or a numerical LP can fail.

The logarithmic barrier is

$$F_t(z)=tJ(z)-\sum_{r=1}^{m}\log(h_r-G_rz),\quad t\leftarrow\mu t.$$

The default μ is 10. Methods include damped Newton with Armijo backtracking, gradient
descent with Armijo or weak Wolfe search, and cyclic coordinate descent using a
one-dimensional Newton update per coordinate with backtracking. Coordinate updates
are not exact minimizations of their one-dimensional barrier functions. The “none”
Newton line search still backtracks to preserve a strict interior.

With slack vector s = h − Gz, Newton uses

$$\nabla F_t=2t\Delta t\,z+G^\top s^{-1},\qquad
 H=2t\Delta t\,I+G^\top\operatorname{diag}(s^{-2})G.$$

It solves Hd = −∇Fₜ rather than explicitly inverting H. The Newton decrement is
used as a centering stopping test. At an exactly centered barrier solution,
J − J* ≤ m/t; default outer stopping is m/t ≤ 1e-5 max(1,J).
A result is labeled `optimal` only when the implementation's centering tests pass
and the gap target is met; otherwise it reports `iteration_limit`. This is a
numerical stopping criterion, not an exact arithmetic proof. Budget-limited gradient
results need independent assessment even when their nominal m/t is small.

An alternative solver retains full accelerations and solves the equality-constrained
Newton system:

$$
 \begin{bmatrix}H&E^\top\\E&0\end{bmatrix}
 \begin{bmatrix}\Delta a\\\nu\end{bmatrix}
 =-\begin{bmatrix}\nabla F_t\\Ea-e\end{bmatrix}.
$$

Feasible and inequality-interior/equality-infeasible starts are supported. Linear
equalities make the equality residual scale by (1−α) per step. The primal active-set
implementation uses working-set KKT solve, blocking-step ratio test,
and removal of constraints with negative multipliers. It is tested on small cases
and is not the production coordination solver.

### Sequential convex programming

Initialize with independent trajectories. At sample time τ for a close pair, use a
unit direction n = d̂/‖d̂‖ from the reference relative position and impose

$$n^\top(p_i(\tau)-p_j(\tau))+s_{ij}(\tau)\ge D,\quad s_{ij}(\tau)\ge0.$$

Since nᵀd ≤ ‖d‖, a zero-slack cut guarantees true separation at that sample. At
coincident references, the direction is chosen perpendicular to relative velocity
when possible, then from pad separation, then a fixed axis. Separation is never
silently skipped because a reference displacement is zero.

Each joint QP retains all easy-problem constraints, adds an infinity-norm position
trust region at the trajectory knots, and minimizes J + μₛΣs. The trust-region
constraint is shown below; it is not imposed separately at every continuous time.

$$\|p_i[k]-\hat p_i[k]\|_\infty\le\rho.$$
 Initial samples are knots within D + 5 m.
Acceptance compares actual versus predicted decrease in a merit function based on
true sampled distance violations. A ratio above 0.1 accepts a step; above 0.75 the
radius can double, up to 1,000 m; rejection halves it. Continuous closest-approach
checks add violating interior sample times and rebuild the joint QP within a budget.

| Default setting | Value |
| --- | ---: |
| Maximum SCP iterations | 50 |
| Initial position trust radius | 20 m |
| Initial / maximum slack penalty | 1e3 / 1e7 |
| Activity buffer | 5 m |
| Maximum sample-refinement rounds | 10 |
| Sample violation tolerance | 1e-6 m |
| Step tolerance | 1e-3 m |
| Relative objective tolerance | 1e-6 |
| Stalled high-penalty iteration count | 5 |
| Retiming workers | 4 |

Persistent sampled violations increase the penalty, capped at 1e7. High-penalty
stagnation can exit early. A convergence flag requires continuous separation,
small sampled violation, and a settled step/objective. Callers still run the complete
trajectory verifier. There is no general convergence, local-optimality, or
global-optimality guarantee. Failure under a schedule is not a proof that no feasible
trajectory exists under it.

### Corridor retiming search

If the original schedule does not yield a successful coordinated candidate,
`coordinate` tests {2,4,8,16} s additions to the takeoff-cell allocations of drones
in conflicting pairs. Intervals are taken from their longest transit cells,
preserving at least six per cell and the total horizon. Geometry is unchanged.
A reported “launch delay” does **not** enforce stationary dwell or change activation
time; it allocates more time inside a takeoff prism.

The default search evaluates candidates in parallel and selects the lowest-effort
successful candidate in that search round. If necessary, it compounds delays greedily
for up to N−1 rounds. It stops when it has a feasible result; “exhaustive” describes
candidate evaluation within a round, not exhaustive exploration of all schedules.
An optional `first-feasible` policy stops sooner and may return a higher effort.
Candidates and failures are saved for inspection.

## Verification and numerical interpretation

`verification.verify` checks shapes/finiteness, time grid, exact dynamics, boundary
states, velocity/acceleration components, and Bézier containment. For cell chains it
also re-certifies every cell against modeled buildings and the map domain. The
shared planner geometry routines are reused in certification; independence here
means checking exported arrays without trusting solver status, not a fully separate
geometry implementation.

For a drone pair on one interval, let r, w, b be relative position, velocity, and
acceleration. Squared distance is quartic. Half its derivative is the cubic

$$\tfrac12(b^\top b)\tau^3+\tfrac32(w^\top b)\tau^2+
(w^\top w+r^\top b)\tau+r^\top w.$$

Evaluate distance at interval endpoints and real in-interval roots of this cubic;
the least value is the interval minimum. The code uses floating-point polynomial
roots and tolerances, so “exact continuous check” means analytic interval minimization
for the model, not symbolic arithmetic or interval-certified numerics. It avoids
missing collisions solely because they occur between sampled knots.

The main tolerance is 1e-4 in the units of each reported residual. A minimum of
9.999998960 m therefore passes the 10 m requirement. Results rounded to 10.000 m
must be read with that tolerance.

`kkt_certificate` reconstructs the reduced QP and obtains nonnegative multipliers by
NNLS on rows with slack ≤ 1e-3. It reports primal violation, acceleration equality
residual, stationarity, complementarity, and λᵀs. Default acceptance requires relative
stationarity ≤ 1e-4, primal violation ≤ 1e-6, a scaled acceleration equality residual
≤ 1e-6, and λᵀs/max(1,J) ≤ 1e-5. Exact KKT conditions suffice for the convex optimum;
the code's finite-tolerance `certified` flag is a numerical optimality diagnostic.
In particular, with nonzero stationarity residual, λᵀs alone is not a rigorous
suboptimality bound. The certificate examines acceleration-derived reduced
coordinates; use `verify` as well to validate saved position and velocity arrays.

### Analytical and regression checks

The test suite checks the kinematic model against stepwise integration and an
analytical minimum-effort rest-to-rest trajectory. With K equally spaced intervals,
step Δt, and unconstrained displacement d, the discrete minimum is

$$J^*=\frac{12\|d\|_2^2}{\Delta t^3 K(K^2-1)}.$$

Further cases deliberately corrupt trajectory states, violate a corridor between
safe knots, or create a between-knot pairwise collision. The continuous verifier
rejects these cases. Tests also cover impossible narrow-tube separation, finite
fallback directions at coincident references, successful SCP repair, and retiming
that preserves the horizon and minimum cell allocations. Custom Newton methods are
compared with reference QPs on constrained synthetic cases. These checks support the
implemented mathematical model; they do not validate wind, vehicle dynamics, roof
accessibility, or actual building heights outside the stated assumptions.

## Implementation details

| Module | Responsibility |
| --- | --- |
| `data.py` | Compressed route loading, deterministic selection, UTM/local frame and IDs |
| `osm.py`, `geometry.py` | Retried Overpass access, polygon reconstruction, height parsing/provenance |
| `planning.py` | Modeled heights, pads, guide paths, certified prisms, interval assignment/retiming |
| `overhead.py` | Earlier two-drone hover-to-hover box scenario, retained for regression |
| `solvers.py` | Shared per-drone CVXPY model and independent solves |
| `descent.py` | Reduced formulation, Phase I, barrier, Newton/KKT and active-set methods |
| `scp.py` | Parameterized joint QPs, directions, trust/penalty updates and schedule search |
| `verification.py` | Continuous feasibility and numerical KKT diagnostics |
| `experiments.py` | Input loading, runners, provenance/metrics, price of realism, JSON serialization |
| `preview.py`, `visualization.py` | Static/standalone previews and diagnostics |
| `viewer.py`, `web/` | Loopback HTTP server, height editor, playback and result cache |

The package is under `src/safe_skies/`, CLI entry points under `scripts/`, and four
editable scenarios under `configs/`. `pyproject.toml` defines Python ≥3.11,<3.15,
seven core dependencies, and separate visualization/development extras. The recorded
version snapshot in `requirements-lock.txt` includes their transitive dependencies;
it is not a hash-locked cross-platform environment.

Independent run bundles include scenario inputs, modeled buildings, corridors,
`trajectories.npz`, `metrics.json`, and `verification.json`. Coordinated bundles add
original/selected corridors, `independent_*`, `independent_same_timing_*`, and
`coordinated_*` arrays, plus `scp_history.json`. Positions/velocities have shape
(N,K+1,3); accelerations have shape (N,K,3); times have shape (K+1,). Failure metadata
is kept and stale trajectory arrays are removed. Plotting entry points add PNG/HTML
artifacts as appropriate.

The viewer serves installed Plotly assets locally, interpolates exact model motion,
compares independent/coordinated modes, and permits edits only to unknown heights.
If coordination fails but independent planning succeeds, it shows the independent
fallback with the reason. Completed results are atomically cached, retaining 16
recent entries; corrupt cache files are treated as misses. The key includes inputs,
settings, edits, and solver source fingerprint computed at server startup. Restart
after code edits and clear the cache after dependency upgrades, since library
versions are not part of the key. Applied edits persist separately from the cache.

## Experimental setup

### Main configuration

| Parameter | Main value |
| --- | --- |
| Instance | `dla5-urban-n3` |
| Drones / buildings | 3 / 1,510 |
| Horizon / intervals / step | 240 s / 240 / 1 s |
| Speed / acceleration | 10 m/s / 3 m/s² per component |
| Pairwise separation | 10 m |
| Unknown building height | 20 m |
| Horizontal / vertical margin | 3 m / 2 m |
| Transit altitude band / ceiling | 8–12 m / 60 m |
| Maximum corridor half-width | 5 m |
| Solver | Clarabel via CVXPY, SciPy canonicalization backend |
| Verification tolerance | 1e-4 |

No randomized planner is used. Selection, rounding, candidate ordering, and fallback
directions are deterministic. Some regression tests use explicitly seeded NumPy
random generators. Floating-point libraries, solver versions, concurrency, and
conditioning can change stopping iterations and runtimes.

Historical tables were recorded in November 2026; original notes identify Linux and
Python 3.14 for the solver comparison. A complete historical hardware/BLAS record is
not available, so timing comparisons are descriptive. The December benchmark run used Linux
x86_64, Python 3.12.3, an Intel Core i7-13620H host reporting 16 online logical CPUs,
and `OPENBLAS_NUM_THREADS=1`, `OMP_NUM_THREADS=1` for benchmark commands. Host activity and concurrent processes were not controlled, so the reported wall
times are descriptive measurements rather than isolated performance comparisons. Package versions include NumPy 2.5.4, SciPy 1.18.1,
CVXPY 1.9.3, Clarabel 0.11.1, OSQP 1.1.3, Shapely 2.2.0, and pyproj 3.8.0.

### Reproduction

From the repository root, after installing `.[dev,viz]`:

```bash
python scripts/check_environment.py
python -m pytest -q
node tests/check_viewer_ui.cjs
ruff check src scripts tests
python scripts/solve_corridors.py
python scripts/solve_coordinated.py
python scripts/compare_easy_methods.py
python scripts/newton_analysis.py
python scripts/newton_analysis.py --synthetic
python scripts/shadow_prices.py
python scripts/run_experiments.py --include-n5
python scripts/collect_figures.py
```

`bash scripts/run_all.sh --with-n5` runs this workflow with logging and updates
the four generated Markdown analysis tables. The five-stop processed input is
already tracked; rebuilding it is optional. Sweeps can take tens of minutes or
longer. `--only` selects named sweep cases and merges them into existing summaries.
See [README.md](README.md) for setup and [data/README.md](data/README.md) for optional
data rebuilding. No live data downloads are needed for the supplied scenarios.


## Benchmark results

### Main three-drone scenario

| Plan | Total J (m²/s³) | Pair 1–2 (m) | Pair 1–3 (m) | Pair 2–3 (m) | Joint verification |
| --- | ---: | ---: | ---: | ---: | --- |
| Independent, original schedule | 89.124611 | 9.285 | 1.946 | 18.152 | Fails separation |
| Independent, selected schedule | 88.804168 | 9.285 | 8.717 | 10.643 | Fails separation |
| Coordinated SCP | 88.825898 | 10.000 | 10.000 | 11.389 | Passes within tolerance |

The selected candidate adds 16 intervals to drone 3's takeoff cell. The selected SCP
solve uses five iterations and two refinement rounds. The minimum stored separation
is 9.999998960 m. Same-timing PoR is +0.024469%; comparison against the original
independent schedule is −0.335163%. The December coordinated runner took 79.86 s, including planning, independent baselines,
candidate search and verification, before the CLI's final plot exports.

### Easy-problem solver comparison

The November solver comparison is recorded in [phase5-results.md](docs/phase5-results.md).

| Historical method | J | Steps | Time (s) | Outcome |
| --- | ---: | ---: | ---: | --- |
| Clarabel QP | 89.1246 | 73 solver iterations, summed | 0.4 | Optimal status, numerical KKT passes |
| Barrier + Newton | 89.1246 | 179 Newton steps | 17.8 | Optimal status, feasibility/KKT passes |
| Barrier + gradient | 1,325.0156 | 29,154 gradient steps | 285.9 | Iteration limit; feasible, KKT fails |

Different software and hardware can give different first-order trajectories and
runtimes. Summed solver iterations, Newton steps, gradient steps, and coordinate
sweeps measure different amounts of work and should not be compared as equal-cost
iterations. The November gradient run uses a budget of 2,000 steps per barrier stage.

A December run of the same three-drone problem provides a second QP/Newton
comparison under the software and thread settings reported above:

| December method | J | Steps | Time (s) | Maximum relative KKT stationarity |
| --- | ---: | ---: | ---: | ---: |
| Clarabel QP | 89.1246111624 | 73 | 0.758 | 5.81e-10 |
| Barrier + Newton | 89.1246197028 | 181 | 89.497 | 4.39e-5 |

Newton's relative objective difference is 9.58e-6 percent. Its three eight-stage
barrier solves passed the continuous verifier and numerical KKT thresholds. The two runs agree closely in objective value despite differing iteration counts
and runtimes; the timing measurements were not made under controlled identical
conditions. A machine-readable record of the December results is available in
[report/benchmark-audit.json](report/benchmark-audit.json).

Historical drone-1 analyses compare reduced Newton and KKT-system Newton at 60
iterations, with trace objectives agreeing to about 1e-8; the infeasible-start version
uses 61 steps and ends with equality residual 2.6e-13. The μ sweep needs
108/65/60/63/66 Newton steps for μ = 2/5/10/50/100. Barrier Hessian conditioning grows
from 3.07e5 to 5.05e11. These are numerical observations, not immunity of Newton to
finite-precision ill-conditioning. See [real analysis](docs/phase6-results.md).

On the historical synthetic case, Newton uses 43 steps; gradient Armijo/Wolfe use
23,309/16,825 steps and coordinate descent 22,166 sweeps, all first-order variants
reporting iteration limits. See [synthetic analysis](docs/phase6-results-synthetic.md).
These figures describe the November experiments; the December QP/Newton
comparison above is a separate measurement.

### Historical parameter sweeps

The following parameter-sweep results were recorded in November 2026. They are
reported separately from the December main-case and QP/Newton measurements. The default runner writes
machine-readable results to `outputs/experiments/summary.json` and `summary.csv`.
“QP infeasible” refers to the fixed-corridor/schedule model, not all possible routes.

| Case | N | D (m) | T (s) | Independent J, original | Independent J, same timing | Coordinated J | PoR (%) | Minimum coordinated distance (m) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `n2` | 2 | 10 | 240 | 71.4756 | 71.4756 | 71.4838 | 0.011 | 10.000 |
| `n3` | 3 | 10 | 240 | 89.1246 | 88.8042 | 88.8259 | 0.0245 | 10.000 |
| `dsafe-5` | 3 | 5 | 240 | 89.7710 | 89.7710 | 89.7994 | 0.032 | 5.000 |
| `dsafe-15` | 3 | 15 | 240 | 88.6780 | 88.6780 | 88.6780 | 0.000 | 15.307 |
| `dsafe-20` | 3 | 20 | 240 | 90.5269 | 90.5269 | 103.9156 | 14.790 | 20.000 |
| `horizon-180` | 3 | 10 | 180 | QP infeasible | — | — | — | — |
| `horizon-210` | 3 | 10 | 210 | QP infeasible | — | — | — | — |
| `horizon-270` | 3 | 10 | 270 | 59.7844 | 59.7844 | 59.9510 | 0.279 | 10.000 |
| `horizon-300` | 3 | 10 | 300 | 41.8928 | 41.8928 | 44.1258 | 5.330 | 10.000 |
| `dsafe-5-pads20` | 3 | 5 | 240 | 90.5269 | 90.5269 | 90.5269 | 0.000 | 8.990 |
| `dsafe-10-pads20` | 3 | 10 | 240 | 90.5269 | 90.5269 | 90.5296 | 0.003 | 10.000 |
| `dsafe-15-pads20` | 3 | 15 | 240 | 90.5269 | 90.5269 | 92.0192 | 1.649 | 15.000 |
| `dsafe-20-pads20` | 3 | 20 | 240 | 90.5269 | 90.5269 | 103.9156 | 14.790 | 20.000 |
| `free-altitude-8-30` | 3 | 10 | 240 | 87.5896 | 87.5896 | 87.7403 | 0.172 | 10.000 |
| `lanes-10-24-38` | 3 | 10 | 240 | 36.4769 | 36.4769 | 36.5062 | 0.080 | 10.000 |
| `unknown-height-4` | 3 | 10 | 240 | 39.0571 | 39.0571 | 39.3971 | 0.870 | 10.000 |
| `unknown-height-10` | 3 | 10 | 240 | 89.1246 | 88.8042 | 88.8259 | 0.0245 | 10.000 |
| `unknown-height-30` | 3 | 10 | 240 | 89.1246 | 88.8042 | 88.8259 | 0.0245 | 10.000 |
| `n5` | 5 | 10 | 240 | 165.7215 | 181.7314 | 186.4604 | 2.602 | 10.000 |

The five-drone result uses two retiming rounds: drone 1 +16 s, drone 2 +4 s. All ten
pairs pass; original independent separation falls to about 0.45 m. The historical
runner time was 558 s. Retiming alone increases independent effort in this case,
unlike N=3.

Moving pad locations with D confounds a separation sweep by changing geometry.
The fixed-20 m-pad sweep keeps the baseline constant and better isolates separation.
Higher lanes allow overflight of more roofs and change guide paths, so their 36.5
objective is not proof that lanes beat free altitude on identical feasible sets.
The wider 8–30 m band preserves the main floor and interval allocation and resolves
conflicts without the selected launch retiming.

Unknown-height settings 10/20/30 m agree in these tests; 4 m lets more roofs be
crossed below the transit band and sharply lowers effort. The guide blocks buildings
whose modeled roof plus 2 m exceeds the 8 m floor. At equality or near geometric
boundaries, cell certification can matter; the experiments do not establish an
unqualified “every height ≥6 m is equivalent” rule.

### Constraint sensitivities

[Shadow-price measurements](docs/phase6-shadow-prices.md) report independent speed
sensitivity −1.9223 m²/s³ per m/s (central finite difference −2.0012). Acceleration
constraints are inactive at the tested optimum. The separation multiplier sum is
0.0433 m²/s³ per metre, compared with a backward finite difference of 0.0365.

These are local sensitivity estimates. The separation figure comes from a re-solved
linearized subproblem, with an objective shift and a reported 4.6 m position change.
SCP failed to reach separation at D + 0.25 m under the saved schedule, so no forward
finite difference is available. This does not prove infeasibility at that parameter,
and the local multiplier must not be extrapolated to a full extra metre or all
alternative schedules.

## Key takeaways

1. Independent optimality does not imply fleet feasibility: two individually verified
   trajectories can pass within 1.95 m.
2. Fixed convex corridors and Bézier controls make the easy problem a convex QP with
   a continuous obstacle-containment certificate, at the cost of conservative routing.
3. SCP plus schedule search resolves the main conflict at small achieved extra effort;
   the method remains heuristic and every final result needs independent verification.
4. Baseline matching matters. A schedule change can raise or lower independent effort,
   so original- and same-timing prices answer different questions.
5. Newton closely matches the production solver, while first-order barrier methods
   struggle under severe conditioning. Iteration budgets and numerical diagnostics
   must be reported alongside feasible trajectories.
6. Larger fleets, required separation, altitude policies, and height assumptions change
   the result substantially. Controlled sweeps must distinguish changes to geometry
   from changes to the coupling constraint.
7. Cached real data and explicit provenance support repeatable offline experiments.
   Model-feasible trajectories remain conditional on uncertain roofs, flat ground,
   accessible pads, and illustrative point-mass dynamics.

Future work could investigate calibrated power, terrain/wind and uncertainty,
physical vehicle limits, richer corridor/schedule optimization, and certified dual
error bounds. None of these extensions is part of the current implementation.
