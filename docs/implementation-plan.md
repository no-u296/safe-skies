# Safe Skies implementation plan

## Implementation update — 16 November 2026 (Phase 6)

See `phase6-status.md`. Added: a solver-independent KKT certificate for the easy QP; Newton
decrement tracing, pure Newton, and equality-constrained Newton on the KKT system (feasible
and infeasible start); barrier analyses (central path, μ trade-off, Phase I); Hessian
conditioning, Wolfe line search and coordinate descent; shadow prices from duals; pads fixed
across the D_safe sweep, free altitude vs fixed lanes and unknown-height robustness cases;
early exit and parallel timing candidates (N=3 coordinated 98 s → 50 s); a LaTeX report
draft (`report/`) and `scripts/collect_figures.py`. N=5 verified (+2.60 %). Not done: an
active-set QP solver (OPT12), parameter citations. Remaining deliverables: the 10-minute
presentation and the final report.

## Implementation update — Phase 5 (course methods, N = 5)

The easy problem now also has the course-method solvers: dynamics and endpoint equalities
eliminated, a Chebyshev-center Phase I, and a log-barrier method centered by Newton or by
gradient descent (`descent.py`, `scripts/compare_easy_methods.py`, `phase5-status.md`). They are
validated against an independent SciPy reference and are intended to be checked against the
CVXPY QP and the continuous verifier in the project environment. The N = 5 instance builder
and experiment case exist but have not been run. Remaining: run the real-scenario comparison
and the N = 5 case, record the results in `phase5-status.md`, then the final report and
presentation.

## Implementation update — 7 November 2026 (Phase 4)

Phase 4 (coordinated SCP) is implemented and verified; see `phase4-status.md`. On
`dla5-urban-n3` the coordinated solution is jointly feasible (all pairs ≥ 10 m), with a
price of realism of +0.025 % against the same-timing independent solve. A 16 s staggered
launch of drone 3 was needed: under the original fixed timing SCP stalls at 6.98 m.
Experiments (N = 2, 3; D_safe 5–20 m; horizon 180–300 s) are in `outputs/experiments/`.
The viewer shows both solutions. Remaining: the course-method comparison (Phase 5's
barrier/gradient/Newton work), N = 5 and the final report.

## Implementation update — 7 November 2026

The repository now runs from a fresh checkout: datasets are tracked in Git (`data/`), and
`bash scripts/setup.sh` builds the environment (Python 3.11 or newer; verified on 3.14,
exact versions in `requirements-lock.txt`). A fresh-venv run reproduced the (then) 23 passing
tests, Ruff, the Node viewer test, the main corridor solve (effort 89.1246 m²/s³, pair
minima 9.285 / 1.946 / 18.152 m) and the overhead regression (effort 11.277, minimum
9.9225 m). Unused dependencies (`pydantic`, `pyyaml`, `requests`, `streamlit`) were
removed. Instance IDs now hash only instance content, so `dla5-n2-87ff14688b` replaces
`dla5-n2-738bfaccc9` for the same selection. Phase status: Phases 0–3 and the
corridor/verification/viewer parts of Phases 5–6 are done; **Phase 4 (coordinated SCP)
is next**, then the course-method comparison and Phase 7 experiments.
The sections below are historical unless they say otherwise.

## Implementation update — 5 November 2026

The main demo now uses `dla5-urban-n3`: three real stops 1.09–1.64 km away,
1,510 buildings, and fixed connected convex corridor chains. Surface pads,
takeoff, transit and landing are implemented; free ground is preferred and
terraces are a documented fallback. Continuous Bezier certificates cover every
assigned prism and the verifier rechecks each prism against modeled buildings.
The nearby two-stop overhead example remains a numerical regression only.

Height policy is explicit tag → levels × 3 m → scenario/manual assumption.
The new cache contains 728 explicit, 591 levels-derived and 191 unknown heights.
The local viewer implements right-click editing of unknown heights, multiple
selections, bulk adjustments/reset, persisted overrides and background re-solves.
It displays extruded buildings, corridors, surface pads and exact playback.
See `phase3-status.md` for current commands, measurements and limitations.

Next: coordinated SCP on the new surface-flight scenario, including continuous
separation refinement, followed by the course-method comparison and experiments.
Earlier milestones below are historical; the overhead simplification is no
longer the main demonstration. The local HTTP viewer replaces the planned
Streamlit frontend for this stage so direct context-menu editing is supported.

## Implementation update — 3 November 2026

Phases 2 and 3 now have a working overhead-baseline implementation. See
`phase2-status.md` for the scenario policy, exact formulation, measured result
and reproduction commands. Numeric choices are editable demonstration
assumptions, not sourced vehicle specifications or team-approved real-flight
parameters. The raw Phase 1 missing heights remain null.

Implemented: fixed overhead box, exact double-integrator QPs, continuous Bezier
corridor/building certificates, exact pairwise minimum separation, saved-run
exports, standalone animated 3D/top-view playback and diagnostic figures.
The first real baseline is individually verified but violates 10 m separation
(9.922468 m minimum). Next implement Phase 4 SCP on the same saved scenario.
Phase 5 verification and Phase 6 playback have been started early to validate
the reference solve. General ordered multi-cell corridors, coordinated SCP,
course-method comparisons and the full Streamlit viewer remain pending.

The remainder retains the original plan and historical decision checklist;
the update above and `phase2-status.md` describe current implementation status.

Prepared 31 October 2026. Status: proposed technical approach, with repository
setup started. Numerical/model choices below require team agreement before
becoming experiment defaults. Read with `master.md` and the Part 1 proposal deck (slides, kept outside this repository).

Setup verified on 31 October 2026 after the user ran `scripts/setup.sh`:
libraries installed; OSQP and Clarabel both solved the known QP with objective 5;
geometry, coordinate transforms, standalone 3D HTML, dependency consistency, and
Ruff passed. Sample LA OSM data is cached (4,504 raw elements) and its checksum
and JSON were verified. The Amazon import contains 9,164 unique routes; see
`data/README.md` for the evaluation-count discrepancy. Raw sources are independent
local copies and a compressed merge is available. Space is no longer a blocker.

Phase 1 update (3 November 2026): route selection, coordinate conversion,
OSM geometry reconstruction and offline previews are implemented. Last reported
validation: eleven offline tests and Ruff pass. The DLA5 stops are 299.76 m and
335.22 m away. Matching OSM download succeeded: 65 elements, 64 footprints,
27 explicit heights and 37 unknown heights, with matching bbox coverage.
The depot overlaps `way/547791516`; the selected stops have no footprint overlaps.
These results were verified in the local processed JSON files. Next resolve
endpoint/launch and missing-height assumptions before Phase 2 corridor construction.
See `phase1-status.md` for the new-chat handoff.

Repository workflow: this is a course project. Work directly on `main` and push
completed changes without PRs. Setup means installing required libraries and
preparing real datasets; extra release/PR infrastructure is unnecessary. Keep
the existing virtual environment for convenience.

## 1. Deliverable and scope

Build a reproducible Python pipeline that takes real delivery locations and
building footprints, solves independent and coordinated drone trajectories,
checks the resulting motion, and exports results for an interactive viewer and
the report. Keep depot-to-stop assignment fixed. No vehicle-routing optimization,
flight hardware integration, or claim of real-world flight certification.

Minimum complete demonstration:

1. A small real instance with one depot and 2 drones, followed by 3–5 drones.
2. Independent convex reference solves and a coordinated SCP solve on the same
   instance, constraints, launch policy, and horizon.
3. Explicit feasibility results and the increase in control effort.
4. An animated 3D scene, synchronized 2D view and diagnostics, plus static figures.
5. Reproduction instructions, source provenance, mathematical formulation, and
   an explanation of model limitations.

## 2. Review of the proposal

The proposal deck and master agree on datasets, double-integrator dynamics, independent
versus coordinated flight, SCP, and price of realism. These refinements are
necessary when translating that proposal to code:

| Issue | Implementation consequence |
| --- | --- |
| The proposal deck calls the easy model a QP | Use componentwise bounds and an infinity-norm trust region for the QP baseline. Euclidean speed/acceleration bounds produce an SOCP; document and optionally compare that variant. |
| Squared acceleration is described as battery cost | Report control effort or an energy proxy. Do not report Wh, battery percentage, or physical energy savings without a calibrated power model. |
| Free space is described as a convex corridor | A union of free-space cells is generally non-convex. Fix a time-indexed sequence of convex polytopes before optimization; do not optimize cell choice inside the easy QP. |
| All drones launch from one point | Specify a launch policy that actually permits separation, including launch/arrival occupancy and activation times. |
| Constraints are imposed at time samples | Verify the piecewise-quadratic motion between samples as well as at knots. |
| Limits are swept to produce delivery-time trade-offs | A fixed horizon remains fixed even when limits change. Sweep horizon duration, or search for a feasible horizon, to study time versus effort. |

A component limit of `v_max` does not imply a Euclidean speed limit of `v_max`.
If a cited physical norm cap is required in a QP, use a conservative box such as
per-axis `v_max/sqrt(3)` and state the conservatism; apply the same principle to
acceleration. Alternatively use the SOCP variant with the physical norm cap.

## 3. Proposed stack and module boundaries

| Layer | Proposed tools | Responsibility |
| --- | --- | --- |
| Runtime | Python 3.11+ (tested on 3.14); isolated virtual environment | One language for data, optimization, checks, and viewer |
| Numerics | NumPy, SciPy | Dynamics matrices, numerical methods, polynomial checks |
| Convex modeling | CVXPY with Clarabel (default) or OSQP | Reference solves and SCP subproblems |
| Geometry | Shapely, pyproj | Building geometry and a local metric CRS |
| Data/config | Standard-library urllib and JSON | Cached OSM access, validated instances, explicit parameters (Pydantic/YAML were dropped as unused) |
| Visualization | Plotly served by a local HTTP viewer (replaced the planned Streamlit app) | Local interactive 3D playback, height editing and diagnostics |
| Report plots | Matplotlib; Plotly HTML exports | Presentation/report figures and a portable interactive artifact |
| Development | pytest, Ruff | Numerical checks and basic lint when useful |

Use direct Overpass requests plus Shapely initially; OSMnx is optional rather
than another required dependency. Requests must handle retries, timeouts, and
cache hits. A browser map/tile service is unnecessary for the first viewer:
render the cached building geometry directly, keeping the demo usable offline.

Package modules as built: `data`, `osm`, `geometry`, `planning`, `overhead` (the earlier
overhead scenario, formerly `models`), `solvers`, `verification`, `experiments`, `viewer`,
`visualization` and `preview`. `solvers.build_drone_qp` and `verification.pairwise_separation`
are the shared pieces for the coordinated SCP solve (a future `scp` module). Add them as needed, not as empty frameworks.
The viewer consumes saved results; it must not re-solve on every playback update.

## 4. Decisions before the first real solve

| Decision | Proposed starting point | What must be settled |
| --- | --- | --- |
| City/depot/stops | Inspect the team's merged Amazon file; shortlist nearby stops at one depot; start with N=2 | Actual file location, route/depot IDs, metric-distance rule, and whether endpoints are inside mapped buildings |
| Flight endpoints | Hover-to-hover planning above depot/dropoffs for the first demonstration | Altitude and connection to cruise corridor; explicitly exclude unmodeled takeoff/landing |
| Launch handling | Separate pads/hover positions in the same depot area for the first baseline | Offsets, separation, and map feasibility; introduce staggered launches only with active-flight semantics |
| Corridor | A simple above-rooftop region first; then fixed connected convex cells if time permits | Height assumptions, altitude feasibility, and whether the corridor includes endpoints |
| Bounds | QP with explicit component bounds; physical-norm SOCP optional | Cited physical caps versus algorithmic choices; no silent equivalence of box and norm limits |
| Boundary velocities | Rest-to-rest unless the endpoint model calls for cruise velocities | Same boundary states in both easy and hard problems |
| Horizon and discretization | Start small, then refine and verify inter-sample behavior | Actual T and Δt; reachability check before calling the solver |
| Separation and margins | Configurable, with a documented modeling rationale | Drone size, buffer, D_safe, building margin, and safety tolerances |
| Missing heights | Use height, then levels conversion; otherwise explicit conservative scenario assumption | No claim that an assumed height is observed or an upper bound on real buildings |
| Course-method comparison | Reduced dynamics with gradient and Newton methods on a barrier formulation | Check required methods in instructor material; strict feasible start/Phase I needed |

Do not infer flight permissions from these choices. Cited vehicle specifications
justify model parameters, while algorithm tolerances and safety buffers need
their own rationale. The overhead-corridor baseline may deliberately remove
building-level route choices; label it clearly and do not present it as weaving
through streets. If heights or endpoints make it infeasible, revise the scenario
explicitly rather than silently relaxing constraints.

## 5. Implementation phases and completion checks

### Phase 0 — Install libraries and prepare the datasets

- Keep package metadata, ignored data/output directories, and setup instructions.
  Preserve the existing master context.
- Create a local environment, install dependencies, and verify both solver
  backends against a known tiny QP. Record installed versions with experiments.
- Import the existing Amazon route files, verify counts, and save a merged file.
  Fetch/cache OSM building data after selecting the first instance bounding box.
- Add `configs/` with a validated scenario once numeric decisions are made.
  Store physical values with units and citations, separate from solver settings.
- Commit and push directly to `main`; no feature-branch or PR process is needed.

Completion: libraries installed, both solver backends checked, Amazon data ready,
and the first OSM query cached once its area is chosen. Large data and generated
runs stay out of Git. No project solver is claimed yet.

### Phase 1 — Inspect real data and construct one reproducible instance

- Locate the existing merged Amazon data, hash it, inspect raw records, and
  verify route counts and depot/dropoff types. Treat 9,184 as a value to check
  against the actual file, not an assertion to hard-code.
- Choose stops by projected metric distance with stable tie-breaking and IDs.
  Detect duplicate coordinates and retain original lat/lng.
- Use a suitable local projected CRS, subtract a local origin, and store the
  forward/inverse transforms. Define altitude relative to a flat local datum;
  terrain is initially unmodeled. Test longitude/latitude axis order.
- Query buildings for a padded area containing the paths and potential detours;
  include relevant ways and building multipolygon relations. Cache the original
  response and reconstruct rings/holes with validation.
- Parse height units and levels carefully. Count explicit heights, levels-only,
  missing, invalid tags, and geometry repairs. Keep source/provenance per building.
- Produce a raw-data inspection summary and 2D building/depot/stop preview.

Completion: deterministic instance IDs and checksums; inspectable real raw data;
plausible distances; valid geometry; measured height coverage; documented missing
height policy. No synthetic fixture substituted for a real-data result.

### Phase 2 — Dynamics, obstacles, and fixed convex corridors

- Define `T+1` position/velocity states and `T` acceleration controls. Use exact
  constant-acceleration dynamics and agreed start/end velocities.
- Represent inflated buildings as extruded geometry. Distinguish observed and
  assumed heights; do not claim an empirical safety guarantee for missing data.
- First construct a convex overhead corridor containing hover endpoints, if the
  selected height/altitude assumptions permit it.
- For richer obstacle avoidance, compute a geometric guide path separately and
  build a fixed ordered chain of safe convex polytopes with overlap. Fix each
  interval's cell assignment before QP construction and include transition
  conditions. Route/cell selection remains preprocessing.
- Avoid assuming safe knots imply a safe arc: constrain the quadratic Bezier
  control points of each constant-acceleration segment to its convex cell
  (including transitions), or refine with explicit segment verification.

Completion: synthetic obstacle/transition cases pass; endpoints and continuous
segments are inside their assigned corridor. Save the corridor for the viewer.

### Phase 3 — Independent convex reference solutions

- Implement the single-drone QP with linear dynamics, endpoint states, box
  limits, altitude, and corridor constraints. Solve separately for each drone.
- Minimize `J = Δt * sum(||a_t||²)`. The Δt factor gives a consistent integral
  approximation across discretizations; for a fixed Δt it leaves the optimizer
  and relative price of realism unchanged from the proposal's expression.
- Record solver status, objective, runtime, residuals, and complete trajectories.
  Reject infeasible/failed solves; independently check inaccurate statuses.
- Verify known small analytical cases and infeasible horizon cases. Plot the
  independent multi-drone trajectories and identify actual separation conflicts.
- Optionally add Euclidean-limit SOCP solves, labeled as a distinct formulation.

Completion: independently verified reference trajectories and objective values;
plots show how drones would fly before pairwise coordination. A conflict-free
case is valid but insufficient alone to demonstrate a coordination benefit.

### Phase 4 — Coordinated SCP solve

- Initialize from independent trajectories. For nonzero relative displacement,
  use the affine separation inner approximation in the master file.
- Use an infinity-norm trust region for QP subproblems. Define a deterministic
  nonzero separating direction/perturbation for coincident reference points;
  never silently skip separation at those points.
- Add penalized separation slacks for feasibility restoration, cap iterations,
  and adapt trust-region size based on progress and constraint violation. Keep
  the penalized merit separate from the physical control-effort objective.
- Require small residuals, negligible slack, stable iterates/objective, and
  independent verification before marking a run feasible. Failed/infeasible
  attempts remain visible in logs and results.
- If verification finds an inter-sample conflict, add constraints at the detected
  times or refine the grid and re-solve. Report failure if the refinement budget
  is exhausted; playback interpolation is not a feasibility repair.

Completion: at least one initially conflicting real instance becomes verified
feasible, or a clearly reported failure with diagnosis. No global-optimality claim
for SCP. Hold pads, time horizon, corridor, and bounds identical in the baseline
and coordinated comparison.

### Phase 5 — Independent verification and numerical-method comparison

Verification takes exported trajectories and the instance, not solver internals:

- Check dimensions, finite values, dynamics residuals, endpoint states, limits,
  altitude bounds, corridor membership, and building intersections.
- For each pair and each common constant-acceleration interval, relative motion
  is quadratic. Squared distance is quartic; evaluate endpoints and real roots
  of its cubic derivative within the interval to find minimum separation.
- Check altitude/component-speed extrema within intervals, and continuous
  corridor/building behavior. Use conservative certificates or polynomial
  boundary checks; dense sampling can supplement but is not a proof.
- Report tolerances, worst violations, times, affected drones/buildings, knot
  versus continuous minimum separation, and objective recomputed from controls.
- Eliminate dynamics for the course-method comparison; preserve endpoint
  equalities through a reduced feasible parameterization. Build a Phase I method
  for a strict inequality-feasible start before using a log barrier. Compare
  selected taught methods against the same reference QP, including feasibility,
  final objective gap, runtime, and meaningful convergence traces.

Completion: verifier detects deliberately corrupted trajectories; known
between-knot collision cases fail. Numerical methods meet documented tolerances
or their failures are reported. Add meaningful model/geometry checks here
and earlier as each component lands.

### Phase 6 — Viewer and report figures

Build the viewer incrementally: Phase 1 map preview, Phase 3 trajectories, Phase
4 baseline/coordinated comparison, and finally full playback and diagnostics.

The local viewer (a Python HTTP server with a Plotly page; Streamlit was not used) provides, or should provide:

- Rotatable 3D extruded buildings, colored drone paths, depot pads, destinations,
  and optional transparent corridors/safety spheres.
- Play/pause and a time slider using exact dynamics interpolation. A synchronized
  top-down view makes small separations easier to inspect.
- Independent/coordinated toggle on identical axes and time scales. When the
  baseline violates separation, mark the collision time and location.
- Objective, proxy-cost increase, minimum separation versus requirement, solve
  time, status, and an explicit verified/failed badge.
- Altitude/speed/acceleration traces, pairwise separation versus time, and SCP
  objective/violation/step histories. Mark knot samples and continuous minima.
- An assumptions/provenance panel and visible OSM attribution. Illustrative
  building heights must be distinguishable from measured height tags.
- Standalone Plotly HTML and static PNG/PDF figure exports; an optional short
  animation export only after basic playback is reliable.

No need for a custom React/WebGL frontend initially. If performance or visual
requirements exceed this viewer, reuse the same saved-run contract in a later
frontend. GitHub Pages can serve static exports; the viewer requires a Python
host. Viewer controls must distinguish changing the view from requesting a new
solve, with cached results as the default presentation path.

Completion: demo works offline from saved artifacts; playback matches verified
states and continuous motion; all plots include units/legends and can be exported.

### Phase 7 — Experiments and submission

- Freeze at least one demonstration instance/config and dependency versions.
- Compare feasible runs at N=2,3,5 where data/geometry permit, using nested stop
  sets for comparability. Add more depots only after the full pipeline works.
- Compute `(J_hard - sum(J_easy_i))/sum(J_easy_i) * 100` only for matching
  formulations and verified solutions; guard zero/near-zero denominators. A
  materially negative value triggers a baseline/tolerance investigation.
- Record unsuccessful runs, seeds, configuration, solver versions, and runtime
  conditions. Use a synthetic crossing case for regression checks if real
  nearest-stop instances are conflict-free; label it synthetic in all figures.
- Optional: compare altitude lanes against free altitude with equivalent endpoint
  and safety policies. Sweep flight duration for time/effort trade-offs.
- Produce the formulation, convergence plots, constraint-verification table,
  price-of-realism results, limitations, presentation, and final report/code.

Completion: another teammate can reproduce a selected run from cached real data
and configuration, inspect the raw data, and open the viewer without re-solving.

## 6. Saved-run contract

Keep optimization and visualization separate through a versioned output format:

| File | Content |
| --- | --- |
| `instance.json` | Source IDs/hashes, CRS/origin, endpoints, pads, limits, Δt/T, launch semantics, height policies, units |
| `buildings.geojson` | Local-meter building footprints with heights and provenance; explicitly document local CRS rather than implying WGS84 GeoJSON interoperability |
| `corridors.json` | Halfspaces and fixed interval-to-cell assignments |
| `trajectories.npz` | Time grid; baseline/coordinated position `(N,T+1,3)`, velocity `(N,T+1,3)`, acceleration `(N,T,3)` |
| `metrics.json` | Solver statuses, recomputed objectives, timing, verification summary, configuration hash and software versions |
| `scp_history.json` | Objective, merit, slack/violation, trust region, acceptance, timing per iteration |
| `verification.json` | Detailed residuals, continuous minima, offending times and IDs, tolerances |
| `figures/` | Static figures and portable interactive exports |

Version the schema and validate it when loading. Store incomplete/failed runs
with explicit status rather than arrays that resemble a completed safe solution.

## 7. Work order and scope control

Phase 0 is complete. Phase 1 data and matching DLA5 geometry are prepared and
reviewed. Next resolve the depot overlap, unknown heights, hover endpoints and
launch separation; save explicit scenario parameters before Phase 2 corridors. Prioritize one verified
end-to-end two-drone case over a broad benchmark or polished frontend.

Suggested team workstreams, to assign together: data/geometry; convex model and
course methods; SCP; verification/viewer/report. Agree on the saved-run contract
first so work can be integrated. These are proposed responsibilities, not assigned
owners. No calendar deadlines are assumed beyond the master file's tentative
mid-November presentation and early-December submission; confirm dates with TAs.

Defer route assignment, large fleets, weather, terrain, calibrated battery models,
hardware execution, and a bespoke 3D website. They are separate scope expansions.

## 8. Technical references for the chosen tools

- CVXPY solver support: https://www.cvxpy.org/tutorial/solvers/
- OSQP problem form: https://osqp.org/docs/solver/
- pyproj coordinate transforms/axis order: https://pyproj4.github.io/pyproj/latest/api/transformer.html
- Plotly animation API and limitations: https://plotly.com/python/animations/

These references support tooling choices, not drone specifications or flight
parameters. Source and verify those when the numeric scenario is selected.
