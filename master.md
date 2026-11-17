# Safe Skies — Master Project File (Part 2 edition)

**Project:** Trajectory Optimization for Collision-Free Multi-Drone Delivery
**Course:** Optimization course project (team of 4)
**Team:** Amogh Gurudatta · Surya Kiran Basava · Varshini Praveen · Varshini Balaji
**Status:** Part 1 (proposal and motivation presentation) is **done**. The team is now starting Part 2.

**Phase 6 update (16 November 2026):** KKT certificates, equality-constrained Newton, barrier
analyses, shadow prices, new sweep cases, faster SCP and a report draft; see `docs/phase6-status.md`.
N = 5 is verified (price of realism +2.60 %).

**Phase 5 update:** the course-method comparison (log-barrier + Newton / gradient descent, `descent.py`)
and the N = 5 setup are implemented; see `docs/phase5-status.md`.

**Current implementation (7 November 2026):** read `README.md`, `docs/phase4-status.md` (hard problem,
SCP: verified, price of realism +0.025 %) and `docs/phase3-status.md` first.
All datasets are tracked in `data/`; `bash scripts/setup.sh` builds the environment (Python 3.11+,
tested on 3.14) and the results below were reproduced from a fresh checkout. The instance ID of the
small DLA5 instance is now `dla5-n2-87ff14688b` (content hash; it was `dla5-n2-738bfaccc9`).
The dated update blocks that follow are historical; machine-specific paths in them no longer apply.
Implementation status as of 5 November 2026:
The main scenario uses three real DLA5 dropoffs 1.09–1.64 km away and 1,510
buildings (728 explicit heights, 591 levels × 3 m, 191 editable unknowns).
Independent QPs model separated nearby surface pads, takeoff, connected convex
transit corridors, and surface landing; terrace fallback is supported.
Individual continuous verification passes; pairwise conflicts remain.
Run `.venv/bin/python scripts/viewer.py` and open `http://127.0.0.1:8765`
for right-click height editing, bulk changes, persisted overrides and re-solves.
The old overhead scenario is retained for regression. Next implement SCP on
the surface-flight model. Parameters remain course-model assumptions.
Updates below record earlier milestones.

**Setup update (31 October 2026):** see `docs/implementation-plan.md` for the
implementation phases. This is a course repo: direct commits/pushes to `main`,
without PRs. The existing route files were located in
a local folder (now imported into `data/raw/amazon/`): actual counts are 6,112 training + 3,052
evaluation = **9,164**, not 9,184. The missing 20 evaluation records are unresolved;
full-dataset counts elsewhere below describe the published dataset or earlier
team reports. Independent local source copies, compressed merge, and manifest are under
`data/raw/amazon/`; details in `data/README.md`. Setup is now verified after the
user ran the script: libraries installed, both solver checks passed, geometry/3D
HTML/dependency/lint checks passed, and sample OSM data was downloaded and verified
(4,504 raw elements). The sample area is not the final experiment selection.
Disk space is cleared.

**Phase 1 update (2 November 2026):** implemented route shortlisting, metric
projection, footprint reconstruction (including multipolygon holes), explicit
height provenance, and offline HTML/PNG previews. Proposed instance:
`dla5-n2-87ff14688b` (then `dla5-n2-738bfaccc9`), two stops 299.76 m and 335.22 m from DLA5. This is a data
instance, not a flight solution. The separate setup cache yields 4,501 footprints
(4,410 explicit heights, 13 levels-based, 78 unknown); matching DLA5 buildings
still need downloading. Nine tests and lint pass. See `docs/phase1-status.md`.

---

## 0. How to use this file

A hand-off summary for teammates, written so it can also be attached to an LLM assistant.

**Rules for an LLM reading this file**

- Items marked **Verified** were checked against real files or documentation. Items marked **UNVERIFIED** or **TODO** are claims to confirm, not facts.
- Do not invent statistics (for example OSM tag-completeness percentages, or drone specs). None have been measured or sourced yet.
- Everything here is a working plan. The team may change scope and parameters. Ask before treating a design choice as final.

---

## 1. Project at a glance

Plan collision-free delivery trajectories for several drones that launch from one depot and fly to different real delivery stops through a real city, avoiding buildings and each other.

- **Easy problem:** one drone, depot to one stop, convex QP.
- **Hard problem:** N drones with a pairwise minimum-separation constraint (non-convex), solved by Sequential Convex Programming (SCP).
- **Headline result:** the *price of realism*, the percentage extra battery cost of safe coordination versus independent flight.
- **Data:** OpenStreetMap building footprints (environment) plus the Amazon Last Mile Routing Research Challenge dataset (real depots and delivery stops).

---

## 2. Course requirements and milestones (professor's handout)

Each group identifies a problem with **real data**, formulates an optimization problem, and applies optimization techniques.

| Milestone | Weight | Status | What it needs |
| --- | --- | --- | --- |
| Project proposal and motivation | 10% | **Done** | 5-min talk to TAs |
| Mathematical formulation | 10% | **Part 2** | Formulate an **easy** and a **hard** problem on the same data: variables, objective, constraints in math form. Easy = LP or unconstrained convex. Hard = adds non-convexity or non-linear constraints |
| Solution | 5% | **Part 2** | Implement and solve (Python recommended). **Verify** the solutions, for example report the final objective value and key variable values |
| Analysis | 5% | **Part 2** | Compare easy and hard: how did the optimal solution change and what is the "price of realism"? Visualize and discuss trade-offs |
| Presentation | — | from early November (sign up for a session early) | 10 min (Project Information.pdf) |
| Final report and code | — | early December | Submit on LMS |

**TODO: confirm with the TAs** whether the formulation is its own deliverable or is covered by the mid-November presentation along with solution and analysis. The handout lists them in sequence, but the exact format and date of the formulation milestone are not spelled out.

Generative AI is allowed at all levels. Our role is verifying and organizing generated content.

**Professor's emphasis:** the data must be *real*, and he asked to **see the raw data**. See §5.3.

---

## 3. Team

Proposal-presentation split (Part 1, for reference): Surya on datasets, Amogh on easy and hard problem, Varshini Praveen on motivation and evaluation metric, Varshini Balaji on the remaining slides.

**Part 2 implementation owners: not assigned yet.** Suggested workstreams (see §8): (A) data pipeline and instance construction, (B) corridor construction, (C) easy-problem solvers, (D) SCP for the hard problem, (E) verification, plots, and analysis.

---

## 4. Problem statement

Drone delivery is scaling in dense cities, so several drones share low-altitude airspace. If each drone flies its own shortest path, the result is near-miss detours that waste battery and risk collisions. This needs a constrained optimization that plans all trajectories jointly.

---

## 5. Data

### 5.1 OpenStreetMap (environment and hazard map)

- Source: <https://www.openstreetmap.org/> · License (ODbL): <https://www.openstreetmap.org/copyright>
- Access: Overpass API. Docs: <https://wiki.openstreetmap.org/wiki/Overpass_API>
- Vector building polygons in **WGS84** lat/lng.

| Field | Type | Use |
| --- | --- | --- |
| `geometry` | Polygon/MultiPolygon | building footprint, core hazard shape |
| `building` | string tag | optional filter (for example drop sheds) |
| `height` | meters, often missing | altitude ceiling per building |
| `building:levels` | integer, often missing | fallback height (about 3 m per level) |

**Verified:** `building`, `height`, `building:levels` are real, standard OSM tags (OSM wiki).
**TODO:** measure actual tag coverage for the chosen bounding box (script in §7.5). It has never been measured.

### 5.2 Amazon Last Mile Routing Research Challenge (depots and delivery stops)

- Citation: Merchan, D., Arora, J., Pachon, J., Konduri, K., Winkenbach, M., Parks, S., Noszek, J. (2022). "2021 Amazon Last Mile Routing Research Challenge: Data Set." *Transportation Science*. <https://doi.org/10.1287/trsc.2022.1173>
- Hosted at: <https://registry.opendata.aws/amazon-last-mile-challenges/> (CC BY-NC 4.0)
- Full dataset: **9,184 routes** (6,112 training + 3,072 evaluation), 2018, five US metro areas: LA, Austin, Boston, Chicago, Seattle (station-code prefixes `DLA`, `DAU`, `DBO`, `DCH`, `DSE`).
- **Status:** the team has downloaded and **merged both splits (9,184 routes)**.

**Verified on the training file (`model_build_inputs/route_data.json`):**

- 6,112 routes, 17 distinct station codes.
- Per-route fields: `station_code`, `stops`, `date_YYYY_MM_DD`, `departure_time_utc`, `executor_capacity_cm3`, `route_score`.
- Per-stop fields: `lat`, `lng`, `type` (`"Station"` = depot, `"Dropoff"` = delivery stop), `zone_id` (NaN for the Station).
- Stops per route: min 33, max 238, average about 148.

**Files we use:** `route_data.json` (training) and `eval_route_data.json` (evaluation).
**Files we do not need:** `package_data.json`, all `travel_times.json` (1.8 GB, road times are meaningless for drones), `actual_sequences.json`, scores, timings.

Note: the dataset paper states delivery coordinates were slightly obfuscated for privacy. This does not matter for a corridor-level model, but is good to know if asked.

### 5.3 Showing the professor the raw data

1. Open the merged or original `route_data.json` on screen (or `head`/`jq` it): real RouteIDs, coordinates, depot-versus-dropoff records.
2. Show the registry page and the paper DOI.
3. For OSM raw data: Overpass Turbo (<https://overpass-turbo.eu/>), where a query with `[out:json]` shows raw JSON in the **Data** tab, or:

```bash
curl -G "https://overpass-api.de/api/interpreter" \
  --data-urlencode 'data=[out:json][timeout:25];way["building"](34.088,-118.295,34.103,-118.276);out tags geom;'
```

That bounding box is only an example near one LA/DLA3 sample route. Recompute it from your own stops and keep it small to avoid timeouts. **This curl has not been run.** Run it once before showing it.

More: Overpass QL <https://wiki.openstreetmap.org/wiki/Overpass_API/Overpass_QL> · examples <https://wiki.openstreetmap.org/wiki/Overpass_API/Overpass_API_by_Example> · Geofabrik <https://www.geofabrik.de/>

---

## 6. Mathematical formulation (the core of Part 2)

### 6.1 Variables

| Symbol | Meaning | Role |
| --- | --- | --- |
| t = 0…T | discrete time step | index |
| Δt | step size | fixed parameter |
| i = 1…N | drone index | index (hard problem) |
| p(i,t) ∈ ℝ³ | position (x, y, z) | decision variable |
| v(i,t) ∈ ℝ³ | velocity | decision variable |
| a(i,t) ∈ ℝ³ | acceleration (control input) | decision variable, the true free choice |
| depot, stop | real coordinates from Amazon data | fixed data, set p₀ and p_T |
| v_max, a_max | speed and acceleration limits | parameters |
| z_min, z_max | altitude bounds | parameters |
| C | convex flight corridor from OSM buildings | fixed constraint set |
| D_safe | minimum drone-to-drone separation | parameter (hard problem) |
| J_easy, J_hard | total objective values | outputs, used for price of realism |

Dynamics (double integrator, exact for piecewise-constant acceleration):
`p(t+1) = p(t) + v(t)·Δt + ½·a(t)·Δt²`, `v(t+1) = v(t) + a(t)·Δt`

### 6.2 Easy problem (one drone, convex QP)

Minimize `J_easy = Σ ‖a(t)‖²` subject to: dynamics; p₀ = depot position, p_T = stop position; ‖v‖ ≤ v_max; ‖a‖ ≤ a_max; z_min ≤ z ≤ z_max; p(t) ∈ C.

With 2-norm balls for v and a this is technically an SOCP. Use box (∞-norm) limits for a pure QP.

### 6.3 Hard problem (N drones, non-convex, solved by SCP)

Same as the easy problem for every drone, plus for all pairs i ≠ j and all t:

`‖p(i,t) − p(j,t)‖ ≥ D_safe`

SCP loop:

1. Initialize with the N independent easy solutions.
2. Linearize around the current iterate. With `d_k = p_i^k − p_j^k`, the first-order Taylor expansion of ‖d‖ gives the linear constraint `d_kᵀ (p_i − p_j) ≥ D_safe · ‖d_k‖`.
3. Add a trust region `‖p − p^k‖ ≤ ρ`.
4. Solve the convex QP and update.
5. Repeat until the trajectories stop changing.

SCP is not an explicitly listed syllabus topic. Frame the convex QP plus descent-method comparison as the core academic contribution, with SCP as the tool that extends it.

### 6.4 Price of realism

`(J_hard − Σᵢ J_easy,i) / Σᵢ J_easy,i × 100%`

### 6.5 Extensions (if time allows)

- **Free altitude versus fixed lanes.** Fixed altitude lanes do not remove conflicts near the depot and stops, where drones are near ground level, and only a few bands exist. Let the solver choose z and compare against a fixed-altitude heuristic.
- **Energy versus delivery time.** The objective minimizes energy, not time. Cheap option: sweep v_max and a_max and plot delivery time against energy. True minimum time is possible by bisection on T (a feasibility QP at each T), but it is a bigger lift.

---

## 7. Data-engineering recipes (code)

### 7.1 Load a route and convert to local meters

```python
import json, numpy as np

# all_routes = merged dict of training + evaluation routes (9,184)
route = next(r for r in all_routes.values() if r["station_code"].startswith("DLA"))
depot = next(s for s in route["stops"].values() if s["type"] == "Station")
dropoffs = [s for s in route["stops"].values() if s["type"] == "Dropoff"]

lat0 = depot["lat"]
def to_xy(lat, lng):               # equirectangular approximation, fine at city scale
    R = 6371000
    x = np.radians(lng - depot["lng"]) * R * np.cos(np.radians(lat0))
    y = np.radians(lat - lat0) * R
    return x, y
```

### 7.2 Pick N drone-feasible stops

A truck route's stops can be kilometers apart, so do not take `dropoffs[:N]`. Pick the nearest to the depot (or cluster by shared `zone_id` prefix):

```python
def dist(a, b): return np.hypot(a["lat"] - b["lat"], a["lng"] - b["lng"])
N = 5
nearby = sorted(dropoffs, key=lambda s: dist(s, depot))[:N]
stops_xy = [to_xy(s["lat"], s["lng"]) for s in nearby]
```

### 7.3 Merge splits (already done by the team; for reference)

```python
all_routes = {**train_routes, **eval_routes}   # 6112 + 3072 = 9184
```

### 7.4 Bounding box for the OSM query

Take min/max lat/lng over the depot and the chosen stops, then add a margin so buildings near the edges are included.

### 7.5 Measure real OSM tag coverage

```python
# pip install osmnx --break-system-packages
import osmnx as ox
bbox = (min_lat, min_lng, max_lat, max_lng)
b = ox.features_from_bbox(bbox=bbox, tags={"building": True})
print("buildings:", len(b))
print("with height:", b["height"].notna().sum() if "height" in b else 0)
print("with building:levels:", b["building:levels"].notna().sum() if "building:levels" in b else 0)
```

Report these real numbers in the formulation and the final report.

---

## 8. Status and plan

### Done

- [x] Topic chosen: multi-drone delivery trajectory optimization.
- [x] Both real datasets identified, cited, and checked (§5).
- [x] Amazon training and evaluation splits downloaded and merged (9,184 routes).
- [x] Initial easy/hard formulation worked out (§6).
- [x] Proposal deck built and **presented**.

### Part 2: left to do

**Step 1. Fix a concrete instance (everyone, short meeting)**

- [ ] Pick the city and depot (LA / `DLA*` was the working example) and N (start small, for example 2 to 5).
- [ ] Choose numeric parameters: T, Δt, v_max, a_max, z_min, z_max, D_safe, the trust-region size ρ. Justify them from a cited source (for example published small delivery-drone specs) rather than picking silently.
- [ ] Choose the stop-selection rule (§7.2).

**Step 2. Data and corridor (workstreams A, B)**

- [ ] Run the OSM coverage check (§7.5) and record real numbers.
- [ ] Build the obstacle set from OSM polygons (project to local meters, assign heights with the fallback rule).
- [ ] Construct the convex corridor C. See §9, items 1 and 2.

**Step 3. Easy problem (workstream C)**

- [ ] Solve with a QP/SOCP solver (for example CVXPY with OSQP or Clarabel) as the reference answer.
- [ ] Implement the course methods by hand and compare convergence (iterations, objective versus iteration, runtime). Suggested route: eliminate the dynamics by writing p and v as affine functions of a, so only a is free; then handle the inequality constraints with a log-barrier and run gradient descent, steepest descent, and Newton's method on the barrier objective. Coordinate descent also applies to the barrier or penalty form. Confirm with the instructor's materials which methods are expected.

**Step 4. Hard problem (workstream D)**

- [ ] Implement SCP (§6.3) with trust region and a convergence test.
- [ ] Resolve the launch-point conflict (§9, item 3) before coding.

**Step 5. Verification and analysis (workstream E)**

- [ ] Verification checks: final objective values, key variable values, maximum speed and acceleration versus limits, corridor membership of every p(i,t), minimum pairwise distance versus D_safe, boundary conditions met.
- [ ] Price of realism across several instances (varying N, depot, stop sets).
- [ ] Extensions: free altitude versus a fixed-altitude heuristic; energy-versus-time sweep.
- [ ] Plots: trajectories over the building map, convergence curves, SCP iterations, price of realism versus N, energy versus time.

**Step 6. Writing**

- [ ] Mathematical formulation write-up (consider LaTeX).
- [ ] Presentation (10 min, sessions from early November) and final report plus code (early December).
- [ ] Confirm the milestone format with the TAs (§2).

---

## 9. Known risks and design decisions to settle

1. **Convexity of the easy problem depends on the corridor.** "Avoid the buildings" is non-convex by itself. To keep the easy problem a genuine QP, C must be a convex set. Two options: (A) a half-space above the tallest building in the area (trivially convex, but forces large climbs and may be unrealistic), or (B) a polytope of linear inequalities around the straight line from depot to stop that excludes nearby buildings (a "safe flight corridor"-style construction; look up the safe-flight-corridor and IRIS-style convex-region methods in the trajectory-planning literature). Decide and document which one you use.
2. **Ground-level endpoints versus an above-rooftop corridor.** The depot and stops are at ground level, but a corridor "above the rooftops" does not contain ground-level points. Define p₀ and p_T as hover points at a chosen altitude above the depot and stop, or make C include a vertical funnel above each endpoint. Otherwise the problem is infeasible as written.
3. **All drones start at the same point.** At t = 0 every p(i,0) equals the depot, so ‖p(i,0) − p(j,0)‖ = 0 and the separation constraint cannot hold. The SCP linearization is also degenerate there (`d_k = 0`). Options: stagger launch times, apply the constraint only after a short initial window, or give each drone its own pad offset.
4. **Stop selection must be drone-feasible.** Pick stops near the depot, otherwise the instance does not resemble anything a battery-limited drone would fly.
5. **SCP may need tuning.** Trust-region size and the initial guess affect convergence. Budget time for this.
6. **OSM height coverage is unknown** until measured (§7.5).
7. **Scope discipline.** We fix a depot-to-stops assignment and optimize trajectories. We are not solving which drone serves which stop (a separate combinatorial routing problem). State this explicitly in the formulation.

---

## Appendix — Part 1 archive (completed)

The proposal deck (12 slides, built in Gamma): Title; Motivation; Datasets; Dataset Detail (OSM); Dataset Detail (Amazon); OSM to Optimization Mapping; What We're Optimizing; Easy Problem; Hard Problem; Evaluation Metrics and Extensions; Summary and Next Steps; Data Sources and Citations. The slide content is reflected in §4 to §6 of this file.

### Link index

- OpenStreetMap: <https://www.openstreetmap.org/> · license <https://www.openstreetmap.org/copyright>
- Overpass API docs: <https://wiki.openstreetmap.org/wiki/Overpass_API> · QL: <https://wiki.openstreetmap.org/wiki/Overpass_API/Overpass_QL> · examples: <https://wiki.openstreetmap.org/wiki/Overpass_API/Overpass_API_by_Example>
- Overpass endpoint: <https://overpass-api.de/api/interpreter> · Overpass Turbo: <https://overpass-turbo.eu/>
- Amazon dataset registry: <https://registry.opendata.aws/amazon-last-mile-challenges/>
- Paper DOI: <https://doi.org/10.1287/trsc.2022.1173>
- Official data-structure docs: <https://github.com/MIT-CAVE/rc-cli/blob/main/templates/data_structures.md>
