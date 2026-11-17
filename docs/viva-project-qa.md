# Viva: the project itself (data, methods, problems, overall idea)

[viva-guide.md](viva-guide.md) and [viva-explained.md](viva-explained.md) cover the theory and the
code. This file covers the other questions the examiners announced: **what data, how and why;
which methods and why; what problems you faced; the overall idea.** All numbers come from the
generated results in `docs/`.

Answers marked *(reasoning)* are design justifications, not measured results. Say them as your
reasoning, not as something you tested.

---

## 1. The overall idea in 30 seconds

Several delivery drones leave one depot for different real customers. Planned one at a time, their
paths can pass 1.95 m apart. We plan paths that stay at least 10 m apart at every instant, using as
little control effort as possible, and measure what that safety costs (the *price of realism*,
+0.025 % for three drones). We solve a convex easy problem per drone, a non-convex hard problem by
sequential convex programming, and verify everything independently of the solver.

The structure that holds it together: **easy problem → hard problem → verification → price of
realism.**

---

## 2. The data: what, how, why

| Question | Answer |
| --- | --- |
| **What did you use?** | Two sources: the Amazon Last Mile Routing Research Challenge (2021) for depot and customer locations, and OpenStreetMap for building footprints and heights. |
| **What exactly from Amazon?** | Only `route_data.json` and `eval_route_data.json`: 9,164 routes, each a list of stops with latitude/longitude and a type (Station = depot, Dropoff = customer). Package, travel-time and sequence files are not used. |
| **Why Amazon?** | It gives real depot and customer positions with realistic distances and spread, instead of invented coordinates. It is *truck* data, not drone data: the drone dynamics and limits are our own illustrative assumptions (10 m/s, 3 m/s², D_safe 10 m). |
| **Why depot DLA5?** | It is the Amazon depot we picked in Southern California (about 33.94° N, 117.30° W); its surroundings have 1,510 mapped buildings, so obstacles matter. *(Say that the choice was ours, not a requirement.)* |
| **Which stops, and how chosen?** | Three dropoffs from one real route, 600–1,800 m from the depot, ranked by how many buildings the straight line crosses (so buildings matter), at least 150 m apart: LY 1.64 km, HT 1.09 km, EN 1.56 km. |
| **Buildings?** | 1,511 raw OSM elements from the Overpass API became 1,510 footprints: 728 with a measured height, 591 with a floor count (× 3 m), 191 with no height. |
| **The 191 unknown heights?** | Assumed 20 m and editable in the viewer. Measured and floor-derived heights are protected from edits. Result: identical for 10, 20 or 30 m; changes only if the buildings are about 4 m or lower. |
| **How processed?** | WGS84 latitude/longitude converted to UTM zone 11N (EPSG:32611), depot at the origin, so everything is in metres on flat ground (x east, y north, z up). |
| **Take-off and landing spots?** | The nearest free ground to each stop (a proxy: OSM alone cannot prove it is a lawn or driveway); rooftops are a last resort. Pads are fixed rest states. |

**Licences and provenance.** Amazon data is CC BY-NC 4.0 (non-commercial academic use only);
OSM is ODbL. The repository keeps SHA-256 checksums and the OSM query and retrieval date, so the
inputs are reproducible: no download is needed to rerun.

**Honest limits of the data (say them before you are asked):**
- Amazon data describes trucks; nothing in it says a drone could fly these routes.
- Flat terrain, point-mass drones, no wind.
- OSM heights are incomplete (191 of 1,510 unknown) and Overpass is a live service, so a re-download
  can differ. This is why the cache and checksum are stored (an earlier retrieval on 5 November had
  a different checksum with the same element count).
- The local evaluation split has 3,052 routes against 3,072 published (combined 9,164 against
  9,184); the reason is not established, so do not guess.

---

## 3. The methods: which and why

**The pipeline.**

| Stage | Method | Why |
| --- | --- | --- |
| Obstacle avoidance | Chain of overlapping convex corridor cells (prisms) around the buildings | Staying inside a convex cell is a linear constraint, which keeps each drone's problem convex. |
| Easy problem (per drone) | Convex QP: minimise Σ‖a‖² with exact double-integrator dynamics, rest start and end, speed/acceleration limits | Convex means any local optimum is global, and it is cheap to solve. |
| Solvers | Clarabel (interior point); from scratch: log-barrier with Newton, gradient descent and coordinate descent | The course methods, compared against a production solver. |
| Optimality proof | KKT certificate on the easy solution | A solver-independent proof the answer is globally optimal. |
| Hard problem | ‖pᵢ(t) − pⱼ(t)‖ ≥ 10 m for every pair and every t: non-convex. Solved by sequential convex programming (SCP) with trust region and penalised slack | Each iteration is a convex QP, so the same tools apply. |
| Launch re-timing | Delay one drone's launch by 2/4/8/16 s when drones share a narrow corridor | SCP alone cannot fix a timing that makes separation impossible. |
| Verification | Continuous-time check between knots | A sampled check can miss a collision between samples. |

**Why not something else?** *(reasoning)*
- **Mixed-integer (big-M) collision avoidance:** needs binary variables for every pair and every
  time step; it does not scale to 240 steps and several drones.
- **Potential fields or random trees (RRT):** no optimality and no guarantee about the effort.
- **Plan each drone independently and hope:** that is exactly the 1.95 m failure the project shows.
- **SCP:** keeps a convex QP at each step, reuses the course's tools, and the final answer can be
  verified exactly. Its cost is that it is only a *local* optimum.

**Why these three solver families?** The course teaches gradient descent, Newton and barrier
methods; the project compares them on a real problem: Newton needed 179 iterations, gradient
descent 29,154 without converging, because the Hessian is badly conditioned (κ up to 5×10¹¹).

**Which result proves the method works?**
- Independent: J = 89.12, closest pair 1.95 m (fails the 10 m requirement).
- Coordinated: J = 88.83, every pair ≥ 10 m, verified in continuous time.
- Price of realism +0.025 % (N = 3), +2.6 % (N = 5), +14.8 % at D_safe = 20 m.

---

## 4. Problems we faced (and what we did)

Tell these as a story: problem → cause → fix. This is the part examiners remember.

| # | Problem | Cause | What we did |
| --- | --- | --- | --- |
| 1 | Independent plans collide (1.95 m) | Each drone is optimal alone; nothing couples them | Formulated the coordinated hard problem. This is the motivation for the project. |
| 2 | SCP stalled at 6.98 m separation | Drones 1 and 3 reach a shared ≤10 m wide, 4 m tall corridor at the same time; no path in it keeps them 10 m apart | Treated the launch timing (our choice, not physics) as a variable: delay a drone, 16 s for drone 3. |
| 3 | Same-timing baseline needed | Re-timing alone lowered the independent cost (89.12 → 88.80); comparing against the original would show −0.3 % and mislead | Define the price of realism against the *same-timing* independent plan. |
| 4 | Pads closer than D_safe made the problem infeasible at t = 0 | Take-off and landing are fixed rest states | Enforced a minimum pad spacing of at least D_safe (and a fixed spacing across a D_safe sweep). |
| 5 | Gradient descent hopeless | Ill-conditioning (κ up to 5×10¹¹): 29,154 iterations, still a 1,386 % gap | Reported it as a finding, and used Newton. This is the course's central lesson. |
| 6 | Active-set method slow | 714 variables and 7,170 inequalities per drone: it changes one constraint at a time | Interior-point methods (Clarabel, and our barrier) handle all at once. |
| 7 | Slow coordinated solve (97.6 s) | 12 candidate launch delays, many hopeless | Stopped stalled SCP early (82.8 s) and ran candidates in parallel (49.7 s); identical result. |
| 8 | Some settings are infeasible | 180 s and 210 s horizons cannot be flown at the speed limit; at D_safe = 20 m, wider than the ≤10 m corridors, the price jumps to +14.8 % | Reported honestly: the code returns "infeasible" instead of inventing a path. |
| 9 | 191 buildings with unknown height | Missing OSM data | Assumed 20 m, editable, kept separate from measured data, and showed the result is insensitive above about 6 m. |
| 10 | Overpass data changes between downloads | It is a live service | Cached raw responses with SHA-256 checksums. |
| 11 | Instance IDs differed between machines | The hash included a local file path | Removed the path from the hash. |
| 12 | A failed run could leave an old result looking current | Stale output files | Failed runs delete the old trajectory and keep only failure metadata; the viewer shows no flight if a solve fails. |

**Honest limitations:** SCP is a local optimum and the timing search is a heuristic; flat terrain;
point-mass drones with no wind; fixed stop-to-drone assignment; the effort is a proxy, not battery
energy; the 191 assumed heights; parameters are illustrative, not a cited vehicle.

---

## 5. Where each answer lives (quick index)

| If asked about… | Read |
| --- | --- |
| The 2-minute story | [viva-guide.md](viva-guide.md) Part A |
| Convexity, duality, KKT, Newton, barrier, SCP | Part B of either viva file ([explained](viva-explained.md) is the gentle version) |
| What a function in the code does | Part C of either file |
| A tricky "why" question | [viva-guide.md](viva-guide.md) Part D |
| Numbers | [viva-guide.md](viva-guide.md) Part E |
| Data provenance details | [data/README.md](../data/README.md) |
| The live demo | [viewer.md](viewer.md#showing-the-viewer-in-the-viva) |
