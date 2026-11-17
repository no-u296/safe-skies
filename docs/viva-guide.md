# Viva guide: Safe Skies

A one-night study guide in reading order.

1. **Part A:** the 2-minute story you must be able to say without notes.
2. **Part B:** the theory taught after convex hulls, but only what this project uses. Each idea
   is built from things you already know: convexity, FONC/SOSC, gradient descent, LP.
3. **Part C:** the implementation, following one real run through the code, with
   `file:line` pointers.
4. **Part D:** likely questions with model answers.
5. **Part E:** numbers to know, and a 20-minute hands-on session.
6. **Project questions** (data, methods, problems faced, the overall idea):
   [viva-project-qa.md](viva-project-qa.md).
7. **A mock viva run-through:** [viva-mock-sequence.md](viva-mock-sequence.md), the likely order of
   questions with answers.
8. **The maths on a board:** [board-formulation.md](board-formulation.md), the one-page version to
   reproduce by hand.
9. **Showing the viewer:** a four-minute live-demo script, what to prepare beforehand and what
   not to do, in [viewer.md](viewer.md#showing-the-viewer-in-the-viva).

New to Parts B and C? Read [viva-explained.md](viva-explained.md) first: the same sections in
plain words, with analogies and hand-checkable examples.

All numbers are from the generated results in `docs/` and `outputs/` (16 November 2026).

---

## Part A: the story (memorize this)

1. **The problem.** Several delivery drones leave one depot for different real customers in
   a real city. Planned independently, their paths can collide. We plan collision-free paths
   that use as little control effort (energy proxy) as possible, and measure what safety
   costs.
2. **The data.**
   - **Depot and customers:** Amazon Last Mile Routing data, 9,164 routes, depot DLA5 near
     about 33.94° N, 117.30° W (Southern California).
   - **Customers chosen:** 3 stops 1.09–1.64 km from the depot.
   - **Buildings:** 1,510 OpenStreetMap footprints. 728 have measured heights, 591 come from
     floor counts × 3 m, and 191 are unknown (assumed 20 m).
3. **Easy problem.** One drone at a time, a *convex QP*: minimize Σ‖a‖² subject to exact
   double-integrator dynamics, start and end at rest on ground pads, speed and acceleration
   limits, and staying inside a chain of convex boxes (prisms) that avoid all buildings.
4. **Result of the easy problem.** All three QPs are optimal (J = 89.12), but two drones pass
   **1.95 m** apart near the depot, which is unsafe (we require 10 m).
5. **Hard problem.** Add ‖pᵢ(t) − pⱼ(t)‖ ≥ 10 m for every pair and *every time*. That is
   non-convex.
   - **Method:** sequential convex programming (SCP): linearize the separation around the
     current paths, solve a QP, repeat.
   - **What actually happened:** with the original timing it was impossible. Two drones share
     a corridor only 10 m wide at the same moment. Delaying drone 3's launch by 16 s fixed it.
6. **Result of the hard problem.** Every pair stays at least 10 m apart in continuous time, at
   J = 88.83. The **price of realism is +0.025 %** against the same-timing independent plan.
   It is +2.6 % for 5 drones and +14.8 % when 20 m separation is required.
7. **How we know it's right.** An independent verifier recomputes everything from the saved
   trajectory. It checks dynamics, limits, corridor containment of the *whole curve*, and the
   exact minimum distance between samples. A **KKT certificate** proves the easy solution is
   globally optimal.

---

## Part B: the theory you need (after convex hulls)

### B1. The standard convex problem, restated (OPT7; you know this)

minimize f(x) subject to gᵢ(x) ≤ 0 (i = 1..m) and hⱼ(x) = 0.

- **When it is convex:** f and every gᵢ are convex, and every hⱼ is **affine**.
- **Why equalities must be affine:** {x : h(x) = 0} is convex only when h is affine in
  general. Our dynamics are linear equalities, which is why they're allowed.
- **Why convexity matters:** in a convex problem every local minimum is global.

**In our project:**

- **Objective:** J = Δt Σ‖a‖² has Hessian 2Δt·I ≻ 0, so it is *strictly* convex and the
  minimizer is unique (SOSC, OPT1–3).
- **Speed and acceleration limits:** |v| ≤ 10 per axis is an ∞-norm ball, which is convex
  (OPT6: norm balls are convex).
- **Corridor cells:** each cell is {x : Ax ≤ b}, an intersection of halfspaces, i.e. a
  **polyhedron** (OPT5, OPT8: intersection preserves convexity).
- **So the easy problem is convex:** a convex quadratic objective with affine and polyhedral
  constraints. That is a **convex QP**.
- **Why the hard problem isn't:** {p : ‖pᵢ − pⱼ‖ ≥ D} is the *outside* of a ball. The outside
  of a convex set is not convex. Take two points on opposite sides of the ball: the segment
  between them passes through it.

### B2. Lagrangian and duality (OPT11): "prices" on constraints

Idea: replace hard constraints with *prices* for violating them.

- **Lagrangian:** L(x, λ, ν) = f(x) + Σ λᵢ gᵢ(x) + Σ νⱼ hⱼ(x), with **λ ≥ 0**.
- **Dual function:** g(λ, ν) = min over x of L(x, λ, ν). It is a minimum of affine functions
  of (λ, ν), so it is always **concave**, even when the problem isn't convex.
- **Weak duality:** for any feasible x and λ ≥ 0, g(λ, ν) ≤ f(x). That holds because λᵢgᵢ ≤ 0
  and hⱼ = 0 at a feasible x, so L ≤ f. **The dual gives a lower bound on the optimum.**
- **Why λ ≥ 0:** if the constraint is violated (gᵢ > 0), the price must *add* cost, never
  reward it.
- **Strong duality:** for convex problems with a strictly feasible point (**Slater's
  condition**), the best lower bound equals the optimum. Our QPs have strictly feasible points:
  Phase I finds one.
- **Meaning of a multiplier (sensitivity):** λᵢ = how much the optimal cost changes if
  constraint i is relaxed by one unit, ∂p*/∂(bound) = −λᵢ.
- **In our project:**
  - **Speed limit:** −Σλ_speed = **−1.92**. Allowing 1 m/s more speed would save 1.92 units of
    effort. A finite difference of real re-solves gave −2.00, which agrees.
  - **Acceleration limit:** never binds, so its λ = 0. Relaxing it changes nothing.
  - **Separation:** Σλ_sep = **0.043** per extra metre of required separation.

### B3. KKT conditions (OPT12): how you *certify* an optimum

For a convex problem with Slater's condition, x\* is optimal **if and only if** there exist
λ\*, ν\* with:

1. **Primal feasibility:** g(x\*) ≤ 0, h(x\*) = 0.
2. **Dual feasibility:** λ\* ≥ 0.
3. **Complementary slackness:** λᵢ\* gᵢ(x\*) = 0 for each i. Either the constraint is
   **active** (gᵢ = 0, a "fence" you are pressed against) or its price is 0.
4. **Stationarity:** ∇f(x\*) + Σ λᵢ\* ∇gᵢ(x\*) + Σ νⱼ\* ∇hⱼ(x\*) = 0. At the optimum, the downhill
   pull of the objective is exactly balanced by the push of the active fences. This is FONC
   (∇f = 0) generalized to constraints.

The picture to give: you are at the lowest point of a hiking area. Either the ground is flat
(∇f = 0), or you lean on fences, and the fences push back exactly as hard as gravity pulls.

**In our project:** `verification.kkt_certificate` (C6) takes a saved trajectory, finds the
active constraints, solves for λ ≥ 0 by nonnegative least squares, and checks all four
conditions.

- **Clarabel QPs:** certified (stationarity residual about 1e-10). Only **42, 116 and 83 of 7,170**
  constraints per drone are tight at the optimum; the rest have room to spare.
- **Gradient descent's answer:** feasible, but it *fails* stationarity. That shows it isn't
  optimal without needing the true answer.

### B4. Quadratic programs and the active-set idea (OPT12)

QP: minimize ½xᵀHx + cᵀx subject to linear constraints. It is convex when H ⪰ 0.

- **With only equalities:** KKT is one linear system, [[H, Aᵀ],[A, 0]] [x; ν] = [−c; b].
- **Active-set method:**
  - Guess which inequalities are active (the working set W) and treat them as equalities.
  - Solve that KKT system.
  - If you hit a new fence on the way, add it (a ratio test, like simplex).
  - If a fence has λ < 0, it is pulling instead of pushing, so drop it.
  - Stop when all λ ≥ 0.
- **Our implementation:** `descent.solve_active_set` (C7).
  - **Small cases:** exact.
  - **Real drone (7,170 constraints, many tight at once):** after 3,000 iterations it is still
    3×10⁻⁵ from optimal.
  - **The lesson:** active-set changes one fence at a time. Interior-point methods handle
    thousands of constraints at once.

### B5. Newton's method (taught today)

- **Gradient descent:** a first-order Taylor model, step −∇f.
- **Newton:** uses the *second-order* Taylor model,
  f(x + d) ≈ f + ∇fᵀd + ½dᵀ∇²f d. Minimizing it over d (set the gradient to 0) gives
  **d = −(∇²f)⁻¹∇f**. That is the minimum of the local quadratic bowl.
- **Newton decrement:** λ² = ∇fᵀ(∇²f)⁻¹∇f. λ²/2 estimates f − f*, so it is the stopping test.
- **Damped Newton:** use a backtracking (Armijo) line search far from the optimum. Near it, a
  full step is accepted and convergence is **quadratic**: the number of correct digits roughly
  doubles each step.
- **Why Newton beats gradient descent:** on an ill-conditioned bowl (condition number κ = λmax
  / λmin of the Hessian) gradient descent zig-zags. Its error shrinks by about (κ−1)/(κ+1) per
  step, so it is hopeless when κ is huge. Newton rescales by the Hessian, so it is unaffected
  by conditioning (affine invariance).
- **In our project:**
  - **Conditioning:** the barrier Hessian's κ grows from **3×10⁵ to 5×10¹¹**.
  - **Iterations:** over the three drones Newton needs 179 iterations (60 for drone 1).
    Gradient descent runs 29,154 and stays far away (J = 1325 vs 89).
  - **Code:** the Newton step is `descent.py:269-272`.

### B6. Equality-constrained minimization (next in class)

minimize f(x) subject to Ex = e. There are two equivalent ways:

1. **Elimination:** write every feasible x as x = x₀ + Nz, where x₀ is one solution and N is a
   basis of the null space of E (EN = 0). Then minimize f(x₀ + Nz) over z, unconstrained.
2. **KKT system:** keep x and solve [[∇²f, Eᵀ],[E, 0]] [Δx; ν] = [−∇f; −(Ex − e)] for each
   Newton step.
   - **Feasible start:** Ex = e already holds, so the right-hand side is [−∇f; 0].
   - **Infeasible start:** the residual Ex − e also shrinks. A full step makes it exactly zero,
     because the constraints are linear.

**In our project:** the six endpoint equalities (arrive at the goal, at rest) are E a = e.

- **`ReducedProblem` uses route 1:** `descent.py:113-114`, a₀ = Eᵀ(EEᵀ)⁻¹e and
  N = `null_space(E)`. This turns 720 accelerations into 714 free variables.
- **`solve_barrier_kkt` uses route 2:** `descent.py:400`. It gives the *same iterates* (J agrees
  to 1e-8, 60 iterations each). That is the theory check.
- **Dynamics elimination:** p and v are linear in a (`response_matrices`, `descent.py:47`), so
  they are eliminated as well.

### B7. Inequality constraints: the barrier (interior-point) method (next in class)

- **Barrier problem:** replace "gᵢ ≤ 0" with a penalty that blows up at the boundary:
  minimize t·f(x) − Σ log(−gᵢ(x)). The log barrier keeps x strictly inside.
- **Central path:** for each t, Newton finds the minimizer x*(t). As t grows, x*(t) moves along
  the central path toward the true optimum.
- **Why the error is at most m/t:** at x*(t), λᵢ = 1/(t·sᵢ) (sᵢ = slack of constraint i) are
  valid dual multipliers. Their duality gap is exactly Σλᵢsᵢ = m/t, where m is the number of
  constraints. So **f(x*(t)) − f* ≤ m/t**, a guaranteed error bound (B2).
- **Outer loop:** t ← μt (μ = 10), and stop when m/t is small.
  - **Small μ:** many easy stages.
  - **Large μ:** few hard stages.
  - **Measured on drone 1:** μ = 2 / 5 / 10 / 50 / 100 needs 108 / 65 / **60** / 63 / 66 Newton
    iterations, a U-shape.
- **Phase I:** the barrier needs a strictly feasible start. We find one with an LP that
  maximizes the smallest slack, the Chebyshev centre (`descent.py:145`).
  - **If no start exists:** the problem has no interior, and we report it. A 180 s horizon
    gives "no_interior": the routes (longer than the straight line) can't be flown from rest
    to rest within the speed and acceleration limits in that time.
- **Interior-point methods** (Clarabel, the solver we use) are refined versions of this idea.

### B8. Sequential convex programming (SCP): the hard problem

The separation set is non-convex, so we approximate it by convex pieces and iterate.

- **The key inequality is your OPT6 first-order condition.** A convex function lies above its
  tangent: f(y) ≥ f(x) + ∇f(x)ᵀ(y − x). The norm is convex, and ∇‖d‖ = d/‖d‖ = n̂. Applying it
  at a reference d̂ gives **‖d‖ ≥ n̂ᵀd** for every d.
- **The linearized constraint:** replace ‖pᵢ − pⱼ‖ ≥ D with **n̂ᵀ(pᵢ − pⱼ) ≥ D**. This is a
  halfspace (linear), and any point satisfying it also satisfies the true constraint, because
  ‖d‖ ≥ n̂ᵀd ≥ D. It is an **inner (conservative) approximation**: safe by construction.
- **Each SCP iteration:**
  1. Linearize around the current paths at sample times.
  2. Add a **trust region** |p − p_ref| ≤ ρ, since the linearization is only good nearby.
  3. Add **slack** s ≥ 0, penalized heavily, so the subproblem is always solvable.
  4. Solve the QP.
  5. Accept the step if the actual improvement is at least 10 % of the predicted improvement;
     grow or shrink ρ.
- **Limits:** it converges to a *local* optimum, so there is no global guarantee. The problem
  is non-convex, so no practical method gives one.
- **Between samples:** the exact continuous check finds the minimum between samples and adds
  that time as a new constraint (refinement).

### B9. LP and simplex (OPT8–10): what's enough here

- **Where an LP appears:** only in Phase I, solved by HiGHS.
- **What to know:** the LP optimum is at a vertex (extreme point; the Fundamental Theorem of
  LP). Simplex walks between adjacent vertices (basic feasible solutions), choosing the
  entering variable by reduced cost and the leaving one by the ratio test.
- **Simplex Phase I:** finds a starting vertex using artificial variables. Our barrier Phase I
  plays the same role: "find any feasible starting point first".
- **Why the easy problem isn't an LP:** the objective is quadratic. Σ|a| (a fuel-like ℓ1
  objective) *would* give an LP. It is a valid alternative design, but squared acceleration is
  smooth and gives smooth paths.

---

## Part C: the implementation, one real run end to end

The commands that run everything are `python scripts/solve_corridors.py` (easy problem) and
`python scripts/solve_coordinated.py` (hard problem). Here is what happens, in order.

### C1. Data → local metres

- **`data.load_routes` (`data.py:13`):** reads the 9,164 Amazon routes (gzip JSON). Each stop
  has lat, lng and a type: Station = depot, Dropoff = customer.
- **`data.local_frame` (`data.py:34`):** picks the UTM zone (EPSG:32611) and makes the depot the
  origin. From here on everything is in metres: x = east, y = north, z = up, flat ground.
- **Stop choice (`scripts/prepare_corridor_instance.py`):**
  - **Candidates:** stops on one real route, 600–1,800 m away.
  - **Ranking:** by how many buildings the straight line crosses, so that buildings matter.
  - **Spacing:** at least 150 m apart.
  - **Result:** LY, HT, EN.

### C2. Buildings

- **`geometry.reconstruct_buildings` (`geometry.py:73`):** turns raw OSM elements into polygons
  (including courtyards), projected to metres.
- **`geometry.building_height` (`geometry.py:25`):** uses the `height` tag, else
  `building:levels` × 3 m, else **unknown**. Unknown stays unknown in the data.
  `planning.model_heights` (`planning.py:16`) then assigns the 20 m assumption, which can be
  edited in the viewer.

### C3. Corridors (`planning.prepare_corridor_scenario`, `planning.py:232`)

For each drone, in order:

1. **Inflate buildings** by 3 m horizontally (`inflated_obstacles`, `:58`).
2. **Pick pads** (`choose_pad`, `:75`): the nearest free ground at least 10 m from other pads.
   The depot itself is inside a warehouse, so the pads end up about 50 m away.
3. **Guide path** (`visibility_path`, `:124`): A* on a visibility graph of building corners.
   This is the shortest route around every building taller than the transit floor (8 m) minus
   the 2 m margin.
4. **Cells** (`prism`, `:167`): around each guide segment, a box oriented along the segment
   (half-width ≤ 5 m), height 8–12 m. Each box is 6 halfspaces, Ax ≤ b. A tall narrow
   **takeoff** prism and **landing** prism connect it to the ground pads.
5. **Certify** (`certify_cell`, `:186`): every box is checked against every inflated building.
6. **Fix the timing** (`:284-299`): each of the 240 intervals is assigned to one cell, at least
   6 per cell, the rest by length. This is done *before* optimizing, and it is what keeps the
   problem convex. Choosing the cell inside the optimizer would be a combinatorial
   (non-convex) choice.

### C4. The easy QP (`solvers.build_drone_qp`, `solvers.py:13`). Read it line by line

- **Variables (line 22):** p and v are (241 × 3); a is (240 × 3).
- **Boundary states (line 23):** start and goal, at rest.
- **Dynamics (lines 25–26):** p⁺ = p + Δt v + ½Δt² a, v⁺ = v + Δt a. This is *exact* for
  constant acceleration on each interval.
- **Limits (lines 28–29):** |v| ≤ 10 and |a| ≤ 3, per axis (∞-norm, so it stays a QP).
- **Corridor (lines 30–39):** for each interval in cell m, the **three Bézier control points**
  p_k, p_k + (Δt/2)v_k and p_{k+1} must satisfy A_m x ≤ b_m.
  - **Why three points:** inside one interval the path is a quadratic curve. A quadratic Bézier
    curve lies inside the convex hull of its control points (your convex-hull topic!), and the
    cell is convex. So if the three points are inside, the *whole curve* is inside.
  - **Why the two knots are not enough:** the curve can bulge outside between them.
- **Objective (`control_effort`, line 46):** Δt Σ‖a‖².
- **Solve (`solve_independent`, line 51):** one QP per drone, solved with Clarabel.

### C5. Verification (`verification.verify`, `verification.py:44`)

It recomputes everything from the saved arrays and never trusts the solver.

- **Dynamics residuals:** about 1e-12 m.
- **Boundary states and limits:** checked against the scenario.
- **Corridor containment:** of the Bézier points, plus a re-certification of every cell against
  the buildings.
- **Exact minimum distance between two drones (`closest_approach`, `:6`):**
  - On one interval, the relative position is r + tv + ½t²a, a quadratic in t.
  - So the squared distance is a quartic in t, and its minimum is at an endpoint or where the
    derivative (a **cubic**) is zero.
  - The code builds the cubic's coefficients (lines 11–12), finds its real roots in the interval,
    and checks them. This is exact; no sampling.
- **`pairwise_separation` (`:21`):** applies `closest_approach` to every pair and every
  interval.

### C6. KKT certificate (`verification.kkt_certificate`, `verification.py:105`)

1. **Rewrite:** express the QP in reduced form (B6): z = Nᵀ(a − a₀).
2. **Slacks:** s = h − Gz. "Active" means s ≤ 1e-3.
3. **Multipliers:** solve min ‖∇J + G_activeᵀλ‖ subject to λ ≥ 0 by NNLS (line 143).
4. **Check:**
   - stationarity residual ≤ 1e-4 (line 148);
   - no violation;
   - duality gap λᵀs ≤ 1e-5·J (line 161). With stationarity, J − J* ≤ λᵀs (B2).

### C7. Course-method solvers (`descent.py`)

- **`ReducedProblem` (`:94`):** eliminates the dynamics and the endpoint equalities (B6),
  leaving min Δt(‖a₀‖² + ‖z‖²) s.t. Gz ≤ h. The Hessian is 2Δt·I, the simplest possible bowl.
- **`phase_one` (`:145`):** the Chebyshev-centre LP for a strictly feasible start (B7).
- **`_center` (`:214`):** minimizes t·J − Σlog(slack) by Newton (`:269-272`: Hessian = Gᵀ
  diag(1/s²) G + t·2Δt·I, step = −H⁻¹g, decrement), by gradient descent, or by coordinate
  descent. Line searches stay strictly inside (Armijo or Wolfe).
- **`solve_barrier` (`:308`):** the outer loop t ← μt until m/t is small (`:330`, `:338`).
- **`solve_barrier_kkt` (`:351`):** the same problem via the KKT system (`:400`).
- **`solve_active_set` (`:493`):** the OPT12 algorithm. The Cholesky solve is at `:523`, the
  ratio test at `:542`.

### C8. SCP (`scp.solve_scp`, `scp.py:188`)

1. **Start** from the independent solution.
2. **Initial samples (`:200`):** every time step where a pair is closer than D + 5 m.
3. **`JointProblem` (`:105`):** one QP containing all drones' easy-problem constraints (it
   reuses `build_drone_qp`), plus for each sample n̂ᵀ(pᵢ(τ) − pⱼ(τ)) ≥ D − s and the trust
   region |p − p_ref| ≤ ρ. The objective is Σ effort + μ·Σslack.
4. **Each iteration:**
   - solve;
   - compute the actual vs predicted improvement of the merit J + μ·violation;
   - set `ratio` (`:230`); accept if > 0.1 (`:232`);
   - if accepted and > 0.75, grow ρ ×2 (`:239`); if rejected, shrink ρ ×0.5 (`:241`);
     in between, keep ρ.
5. **Refinement (`:265`):** run the exact verifier routine; if the true minimum between samples
   still violates, add that time as a new sample and rebuild.
6. **Penalty (`:279`):** if violation persists, μ ×10.
7. **Converged:** no violation, the exact minimum ≥ D, and the steps are tiny.
8. **Early exit (`:256`):** if separation stops improving at a high penalty, this timing can't
   work.

### C9. Re-timing (`scp.coordinate`, `scp.py:328`; `planning.retime_launch`, `planning.py:203`)

- **Problem:** with the original timing, drones 1 and 3 are in the same 10 m-wide corridor at
  the same moment, so SCP stalls at 6.98 m.
- **Fix:** try launch delays of 2/4/8/16 s for the drones in conflict. A delay means more
  intervals waiting in the takeoff cell, taken from the longest transit cells, so the horizon
  stays 240 s. The 12 candidates run in parallel.
- **Pick:** the cheapest candidate that verifies. That was drone 3 delayed by 16 s.

### C10. Experiment and price of realism (`experiments.run_coordinated_experiment`, `experiments.py:80`)

1. Run the baseline, `coordinate`, then `verify` on everything.
2. Save `outputs/coordinated/dla5-urban-n3/` (metrics, trajectories, verification, figures).
3. Compute the price of realism = (J_coord − J_indep, same timing) / J_indep, same timing ×
   100 (`price_of_realism`, `:73`).

**Why "same timing":** the delay alone changes the independent cost (89.12 → 88.80). Comparing
against the same timing isolates the cost of coordination itself.

---

## Part D: likely questions and answers

**Q: Your code solves constrained problems. Have you covered that in class?**
Equality-constrained Newton and the barrier method are coming up in class, so those two parts
are ahead of the lectures: we read ahead and implemented them. Newton's method, QP/KKT
(OPT12) and duality (OPT11) are already covered, and the KKT certificate and shadow prices use
those. Short versions if pushed (details in B6 and B7):

- **Equality constraints:** only move along the allowed "rail" (the null space), or add a
  multiplier per equation and solve one bigger linear system. Both gave the same iterates.
- **Inequality constraints:** a log barrier acts like an electric fence that keeps the point
  strictly inside. We raise t step by step, and the error is at most m/t.
- **If asked something beyond that:** say "that is the part we haven't covered yet," and fall
  back on the KKT picture, which you know.

**Q: Why is the easy problem convex?**
The objective has Hessian 2Δt·I ≻ 0. The dynamics and boundary conditions are linear
equalities. The limits are ∞-norm balls (convex), and the corridor cells are polyhedra. All
convex, so it is a convex QP, and any local minimum is the global one.

**Q: The handout says "easy = LP or unconstrained convex". Yours is a constrained QP?**
It was proposed and approved as a QP. Also, the barrier method turns it into a sequence of
*unconstrained* convex problems (t·J − Σlog s), which is exactly how we solve it by hand. An LP
variant is possible with an ℓ1 objective Σ|a|.

**Q: Why per-axis limits instead of ‖v‖₂ ≤ 10?**
Per-axis limits keep the problem a QP. A Euclidean limit is a second-order cone constraint,
which makes it an SOCP (still convex, but a different class). Per-axis limits are slightly
looser: the true speed can reach 10√3 ≈ 17 m/s diagonally.

**Q: How do you know the drone doesn't hit a building *between* time samples?**
On each interval the path is a quadratic Bézier curve. It lies in the convex hull of its three
control points, and we constrain all three to the convex cell, so the entire curve is inside.

**Q: Why is the hard problem non-convex?**
‖pᵢ − pⱼ‖ ≥ D is the outside of a ball, which is not convex: the midpoint of two feasible
points can be inside the ball.

**Q: Why is your SCP linearization safe?**
A convex function lies above its tangent, so ‖d‖ ≥ n̂ᵀd with n̂ = d̂/‖d̂‖. If the linear
constraint n̂ᵀd ≥ D holds, then ‖d‖ ≥ D holds too. It is an inner approximation, so every
accepted iterate with zero slack is truly safe at those samples.

**Q: What are the trust region and the slack for?**
The linearization is only accurate near the reference, so the trust region keeps steps local.
Slack keeps every subproblem feasible even when separation can't be achieved yet; it is
penalized, so it is driven to zero.

**Q: Is the SCP solution optimal?**
Only locally. The problem is non-convex, so SCP has no global guarantee. But we can bound the
gap. The independent plan with the same timing is the *same problem without the separation
constraints*, a relaxation, and it is solved to global optimality (convex QP, KKT-certified).
So it is a true lower bound: J* ≥ 88.8042. Our coordinated solution is 88.8259, so **for that
timing it is within 0.025 % of the global optimum.** That is a strong answer.

**Q: Why didn't SCP work at first, and why is re-timing legitimate?**
The fixed timing put two drones in the same ≤10 m-wide corridor at the same time. No path
inside the corridor can keep them 10 m apart, so SCP stalled at 6.98 m. The timing assignment
is something *we* chose before optimizing, not a physical rule. Changing it (a staggered
launch) keeps the physics, pads, horizon, limits and corridors identical.

**Q: What is the price of realism, and why is it so small?**
It is the extra effort for coordination: (J_hard − J_easy)/J_easy = +0.025 % for 3 drones. The
conflict happens briefly near the depot, and a launch delay plus small deviations fix it. It
grows with fleet size (+2.6 % for N = 5) and with required separation (+14.8 % at 20 m), once
the separation exceeds the corridor width.

**Q: Why compare against "same timing"?**
The launch delay alone changes the independent cost (89.12 → 88.80). Using the baseline with
the same timing isolates the effect of the separation constraint.

**Q: How do you verify the solution?**
An independent verifier recomputes everything from the saved trajectory:

- dynamics residuals of about 1e-12 m;
- limits, and corridor containment of the Bézier control points;
- re-certification of every corridor cell against the buildings;
- the exact continuous minimum distance (roots of a cubic per interval).

For optimality of the easy problem, a KKT certificate checks all four conditions.

**Q: Explain the KKT conditions and what your certificate showed.**
They are primal feasibility, dual feasibility (λ ≥ 0), complementary slackness and
stationarity (B3). For a convex problem they are sufficient for global optimality. Clarabel's
solutions pass with a residual of about 1e-10, and only about 40–120 of 7,170 constraints are
tight.
Gradient descent's answer is feasible but fails stationarity, so it is provably not optimal.

**Q: What does a Lagrange multiplier mean physically here?**
It is the marginal cost of a constraint. For the speed limit, Σλ = 1.92: a 1 m/s faster drone
saves about 1.92 units of effort, confirmed by re-solving (2.00). The acceleration limit's λ
is 0 because it never binds; that is complementary slackness. For separation, 0.043 per metre.

**Q: Why does Newton beat gradient descent so badly here?**
The barrier Hessian becomes very ill-conditioned (κ up to 5×10¹¹). Gradient descent's rate
depends on κ, so it zig-zags. Newton uses the Hessian to rescale, so it is unaffected (affine
invariant) and converges quadratically near the optimum. Measured: 60 Newton iterations
against more than 29,000 gradient iterations that stayed far away.

**Q: What does the barrier parameter μ do?**
After each centering, t ← μt. A small μ means many easy stages; a large μ means few hard ones.
Measured: the total Newton iterations are lowest at μ = 10 (60), against 108 at μ = 2.

**Q: How does the barrier method know how close it is to optimal?**
At the centred point, λᵢ = 1/(t·sᵢ) are dual-feasible multipliers with duality gap m/t. So
f − f* ≤ m/t, where m = 7,170 constraints. We stop when m/t ≤ 1e-5·J.

**Q: What is Phase I?**
A preliminary problem that finds a strictly feasible start: maximize the minimum slack (an LP).
If the best slack is ≤ 0 there is no interior, so the problem is infeasible. That is how the
180 s horizon is detected.

**Q: Elimination vs the KKT system for the equality constraints?**
Elimination writes a = a₀ + Nz with EN = 0 and optimizes z, unconstrained by the equalities.
The KKT approach keeps a and solves [[H, Eᵀ],[E, 0]] for each step. They give identical
iterates (checked to 1e-8). Elimination gives a smaller system (714 vs 726 unknowns) but needs
the null-space basis.

**Q: Why the active-set method was slow on your problem?**
It changes one constraint per iteration. With 7,170 constraints, many tight at once
(degenerate), it made thousands of add/drop moves. Interior-point methods treat all
constraints at once through the barrier.

**Q: What about the 191 buildings with unknown height?**
They are assumed 20 m and can be edited. The result is identical for 10, 20 or 30 m, because
anything ≥ 6 m blocks the 8 m flight floor. At 4 m they can be overflown and the cost changes
completely (J 89 → 39). So the result is robust unless those buildings are very low.

**Q: Free altitude vs fixed lanes?**

- **Free altitude (8–30 m band):** the drones separate vertically, with no launch delay
  needed, at +0.17 %, and the cost is 1.2 % lower than in the narrow band.
- **Fixed lanes (10/24/38 m):** high lanes clear roofs, so the routes are much straighter
  (J 36.5). It is a trade-off of altitude for effort.

**Q: What is control effort? Is it battery energy?**
It is Δt Σ‖a‖², in m²/s³: a proxy for energy, not a calibrated battery model. We say
"effort", not "battery %".

**Q: Limitations?**

- SCP's local optimality and the heuristic timing search.
- Flat terrain.
- 191 assumed heights.
- Illustrative parameters (10 m/s, 3 m/s², 10 m), not cited vehicle specs.
- The energy proxy.
- Fixed stop-to-drone assignment (no routing).
- Point-mass drones; no wind.

**Q: How long does it take?**

- Independent QPs: about 0.4 s.
- Coordinated (N = 3): about 50 s, mostly the launch-delay search over 12 candidates in
  parallel.
- N = 5: about 9 minutes.
- In the viewer, a repeated identical solve is read from an on-disk cache (keyed on inputs,
  settings, height edits and the solver source), so it is instant. See [viewer.md](viewer.md).

---

## Part E: numbers to know, and a hands-on session

| Quantity | Value |
| --- | --- |
| Routes / buildings | 9,164 / 1,510 (728 measured, 591 from floors, 191 unknown) |
| Stops | LY 1.64 km, HT 1.09 km, EN 1.56 km |
| Horizon / intervals / Δt | 240 s / 240 / 1 s |
| Limits | 10 m/s and 3 m/s² per axis; D_safe = 10 m |
| Margins / band | 3 m horizontal, 2 m vertical; transit 8–12 m; cell half-width ≤ 5 m |
| Independent J | 89.1246 (16.17 + 55.31 + 17.65); minima 9.285 / **1.946** / 18.152 m |
| Coordinated J | 88.8259; drone 3 +16 s; minima 10.0 / 10.0 / 11.389 m |
| Price of realism | **+0.025 %** (N = 3); +0.011 % (N = 2); +2.60 % (N = 5) |
| D_safe sweep (pads fixed) | 0 / 0.003 / 1.65 / 14.8 % for 5 / 10 / 15 / 20 m |
| Reduced QP size | 714 variables, 7,170 inequalities per drone |
| Newton vs gradient descent | 179 vs 29,154 iterations (three drones); κ up to 5×10¹¹ |
| Shadow prices | speed −1.92 per m/s; separation 0.043 per m |

**Hands-on (about 20 minutes), run from the repository root:**

```bash
source .venv/bin/activate
python scripts/solve_corridors.py        # easy problem: watch the minima print (1.946 m)
python scripts/compare_easy_methods.py --synthetic   # QP vs Newton vs gradient descent, KKT column
python scripts/newton_analysis.py --synthetic        # decrement, μ trade-off, Phase I
python scripts/viewer.py                 # http://127.0.0.1:8765, toggle Coordinated/Independent
                                         # (first start ~50 s, then cached: see docs/viewer.md)
```

Then open `outputs/figures/` and be able to explain each figure in one sentence:

- **03:** the separation over time, independent vs coordinated.
- **06:** the price of realism vs D_safe, effort vs horizon, and price vs fleet size.
- **08:** the Newton decrement, central path and μ.
- **09:** gradient descent vs Newton, and the Hessian conditioning.
