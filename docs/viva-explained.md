# Viva guide, explained slowly

A plain-language companion to [viva-guide.md](viva-guide.md), Parts B and C. Read a section
here first, then the matching section of the guide (same numbers: B1–B9, C1–C10). Every idea
gets:

- **an analogy**, for intuition;
- **a tiny example** small enough to check by hand;
- **where it shows up** in the project.

You do not need to memorize formulas. In the viva, a clear picture plus one sentence on how
the project uses it is worth more than a derivation.

---

## Part B in plain words

### B0. What "optimization" means (the vocabulary)

Every optimization problem has three parts:

| Word | Meaning | In our project |
| --- | --- | --- |
| **Variables** | the things you are allowed to choose | each drone's position, velocity and acceleration at each of 240 time steps |
| **Objective** | the score you want as small as possible | control effort J = Δt Σ‖a‖² (how hard the motors work) |
| **Constraints** | the rules every answer must obey | physics, speed limits, stay inside the safe boxes, stay 10 m from other drones |

- **Feasible:** a choice that obeys all the rules.
- **Optimal:** the feasible choice with the smallest objective.

**Analogy:** planning a road trip. The variables are your route and speed. The objective is
fuel used. The constraints are the roads, the speed limits and arriving by 6 pm.

**Why squared acceleration?** Squaring punishes harsh moves much more than gentle ones
(2² = 4, but 1² + 1² = 2), so the optimizer spreads effort out and produces smooth flight.
It is a standard stand-in for energy.

---

### B1. Convex problems: why "convex" is the magic word

**Picture a bowl.** A convex function looks like a bowl: wherever you stand, going downhill
takes you to the single bottom. A non-convex function is like a mountain range, with many
valleys. Walking downhill gets you to *a* valley, not necessarily the lowest one.

**A convex set** has no dents or holes: pick any two points in it, and the straight line
between them stays inside.

- **Convex:** a box, a ball, a triangle, a room.
- **Not convex:** a doughnut, an L-shape, the outside of a ball.

**A convex problem** has a bowl-shaped objective and a convex set of allowed answers. The
payoff is that **any local minimum is the global minimum**. If the solver stops because
nothing nearby is better, the answer is the best in the whole world. No other valley can
hide.

**Why each piece of our easy problem is convex:**

- **Objective Σ‖a‖²:** a sum of squares, which is the simplest bowl. Its Hessian (matrix of
  second derivatives) is 2Δt times the identity, so it is curved the same amount in every
  direction. *Strictly* convex means there is exactly one bottom, so the answer is unique.
- **Physics p⁺ = p + Δt v + ½Δt² a:** these are **linear** equations. Linear equations
  describe flat things (lines, planes), and flat things are convex.
  - **Equalities must be linear:** the equation x² + y² = 1 describes a circle (the curve, not
    the disc), which is not convex. That's why equality constraints must be linear.
- **Speed limit |vₓ| ≤ 10, |v_y| ≤ 10, |v_z| ≤ 10:** the allowed velocities form a cube,
  which is convex.
- **Safe boxes {x : Ax ≤ b}:** each row aᵀx ≤ b keeps you on one side of a flat wall (a
  *halfspace*). A box is 6 walls, and an intersection of convex sets is convex, so the box is
  convex.

So the easy problem is a **convex QP**: a quadratic (bowl) objective with linear rules.

**Why the hard problem isn't convex:** "stay at least 10 m away from the other drone" means
"stay **outside** a ball". Take two allowed points on opposite sides of the ball. The line
between them goes through the forbidden ball, so the set has a hole. Not convex.

> **Viva line:** "The easy problem is convex because the objective is a sum of squares and
> every constraint is linear or a box. The separation constraint keeps you outside a ball,
> and the outside of a ball is not convex."

---

### B2. Lagrange multipliers and duality: constraints as prices

**The analogy: replace rules with fines.** Instead of a hard rule "don't park here", the
city charges a fine λ for parking there.

- **Fine too low:** you park there anyway (you violate the rule).
- **Fine just right:** you behave exactly as if the rule were absolute.

That "just right" fine is the **Lagrange multiplier**. The **Lagrangian** is the objective
plus all the fines:

L(x, λ) = f(x) + Σ λᵢ · gᵢ(x), with each rule written as gᵢ(x) ≤ 0.

**Why λ ≥ 0:** a fine must *cost* you when you break the rule (gᵢ > 0). A negative fine
would reward breaking it.

**A multiplier is a price, the most useful idea for the viva.** λᵢ says how much the best
cost would change if rule i were loosened by one unit.

- **λ = 0:** the rule doesn't matter right now; loosening it changes nothing.
- **Large λ:** the rule is really hurting you.

Economists call it a **shadow price**.

**Tiny example.** Minimize x² subject to x ≥ 1.

- **Answer:** x = 1, cost 1.
- **Loosen the rule:** with x ≥ 1.1 the cost is 1.21; it rose by about 2 per unit of
  tightening.
- **The multiplier:** λ = 2. You can get it from KKT (B3): 2x − λ = 0 at x = 1.

**Duality: a guaranteed lower bound.** For each choice of fines λ ≥ 0, compute
g(λ) = min over x of L(x, λ), the cheapest you could do if you were allowed to break the
rules but had to pay the fines.

- **The guarantee:** g(λ) is **never above** the true optimum (weak duality). At any
  rule-following point, every fine term λᵢgᵢ is ≤ 0, so the fines can only lower the score.
- **Exam analogy:** the dual is a "cheat sheet" bound. However you set the fines, you can't do
  better than the honest optimum.
- **Same example:** L = x² + λ(1 − x).
  - **Inner minimum:** x = λ/2, giving g(λ) = λ − λ²/4.
  - **Try λ = 1:** g = 0.75 ≤ 1. ✓
  - **Best λ = 2:** g = 1, exactly the optimum.

**Strong duality:** for convex problems with a strictly feasible point (**Slater's
condition**: some point satisfies every inequality with room to spare), the best lower bound
*equals* the optimum. Our QPs have such points, and Phase I (B7) actually finds one.

**In the project (`scripts/shadow_prices.py`):**

- **Speed limit:** price −1.92. Letting drones fly 1 m/s faster would save about 1.92 units of
  effort. Re-solving with a faster limit gave −2.00, so the price is real.
- **Acceleration limit:** price 0. The drones never need full acceleration, so loosening it
  would do nothing.
- **Separation:** price 0.043 per metre. Requiring 11 m instead of 10 m would cost about 0.05 %
  more effort.

---

### B3. KKT conditions: how to *prove* an answer is the best

**Analogy: a ball resting in a fenced field.** Gravity pulls the ball downhill (that is
−∇f, the direction of decreasing cost). The ball stops for one of two reasons:

- **The ground is flat** where it is (∇f = 0, the FONC you know); or
- **It is pressed against fences**, and they push back exactly as hard as gravity pulls.

The KKT conditions are just that balance written as math. A point x is optimal (for a convex
problem with Slater) **if and only if** some multipliers λ make all four of these true:

| Condition | Plain meaning | Ball picture |
| --- | --- | --- |
| 1. Primal feasibility | x obeys every rule | the ball is inside the field |
| 2. Dual feasibility | every λ ≥ 0 | fences can only push, never pull |
| 3. Complementary slackness | λᵢ · gᵢ(x) = 0 | a fence pushes only if the ball touches it |
| 4. Stationarity | ∇f + Σλᵢ∇gᵢ = 0 | the pushes exactly cancel gravity |

**Complementary slackness in words:** for each rule, either you are right up against it
(*active* or *tight*), or its price is zero. A fence you aren't touching can't push you.

**Tiny example, again.** Minimize x² subject to x ≥ 1 (g = 1 − x ≤ 0).

- **Stationarity:** 2x − λ = 0. At x = 1 that gives λ = 2 ≥ 0. ✓
- **Complementary slackness:** the rule is tight (g = 0), so λ may be non-zero. ✓
- **A looser rule, x ≥ −1:** the answer is x = 0, and the fence isn't touched, so λ = 0. That
  is complementary slackness at work.

**In the project (`verification.kkt_certificate`):**

- **What it does:** takes a saved answer, finds the rules that are tight, solves for
  multipliers λ ≥ 0 that best balance the gradient (by nonnegative least squares), and checks
  all four conditions.
- **The result:** Clarabel's answers pass. Only 42, 116 and 83 of 7,170 rules per drone are
  tight; the rest have room to spare. Gradient descent's answer obeys the rules but *fails*
  stationarity: the forces don't balance, so the ball would still roll.
- **Why it's worth saying:** the certificate doesn't need to know the true optimum. It proves
  optimality from the answer alone.

---

### B4. QPs and the active-set method

**QP** = quadratic programme: a bowl-shaped objective with linear rules. Our easy problem is
one.

**Active set: "guess which fences you'll lean on".** If you knew which rules are tight at
the answer, you could treat them as equalities, ignore the rest, and solve one linear system.
The active-set method guesses and corrects:

1. Start at a feasible point with a guess W of the tight rules (the *working set*).
2. Solve the problem with the rules in W treated as walls you slide along.
3. **Blocked on the way?** If moving toward that solution would cross a new fence, stop at
   the fence and add it to W. Finding the first fence you hit is a *ratio test*, the same idea
   as in simplex.
4. **A fence pulling?** If some fence in W has a negative multiplier, it is pulling you
   back, which means you would do better moving away from it. Remove it from W.
5. Stop when no step helps and every λ ≥ 0.

**Analogy:** moving furniture in a dark room. You push until you bump a wall, then slide along
it, and step away from walls that are holding you back.

**In the project (`descent.solve_active_set`):**

- **Small cases:** exact.
- **A real drone:** it is very slow. It changes one fence per step, but hundreds of fences are
  tight, so after 3,000 iterations it is still 3×10⁻⁵ away.
- **Lesson:** interior-point methods (B7, Clarabel) handle thousands of constraints at once,
  which is why they are used in practice.

---

### B5. Newton's method

**Gradient descent:** look at the slope and step downhill. It only knows *which way* is down,
not *how far* the bottom is.

**Newton:** look at the slope *and* the curvature, fit a parabola (a bowl) to the function
where you stand, and jump straight to that bowl's bottom.

- **In 1-D:** x_new = x − f′(x) / f″(x).
- **In many dimensions:** step d = −H⁻¹∇f (H = Hessian).

**Analogy:** gradient descent is a blindfolded hiker taking small careful steps downhill.
Newton is a hiker who feels the shape of the slope under their feet, says "this looks like a
bowl whose bottom is 3 m that way", and jumps there.

**Why it's fast (quadratic convergence).** Near the answer, the error gets *squared* each
step, so the number of correct digits roughly doubles.

**Tiny example:** minimize f(x) = x − ln x (the answer is x = 1).

- **Derivatives:** f′ = 1 − 1/x and f″ = 1/x², so x_new = 2x − x². Starting at x = 0.5:

| Step | x | Error 1 − x |
| --- | --- | --- |
| 0 | 0.5 | 0.5 |
| 1 | 0.75 | 0.25 |
| 2 | 0.9375 | 0.0625 |
| 3 | 0.99609 | 0.0039 |
| 4 | 0.999985 | 0.000015 |

The error squares each time: 0.5 → 0.25 → 0.0625 → 0.0039 → 0.000015.

- **A pure bowl:** if f is exactly a bowl (a quadratic), Newton lands on the answer in **one
  step**.

**Damped Newton.** Far from the answer the parabola fit can be bad, so take a shorter step
when the full one doesn't decrease f enough (backtracking line search, Armijo). Near the
answer, full steps work and quadratic convergence kicks in.

**Newton decrement λ².** It estimates how much lower the bottom is from where you stand
(about λ²/2), and it is the stopping test: stop when it is tiny.

**Why gradient descent fails on our problem: the narrow valley.**

- **The problem:** imagine f = x² + 1000y², a valley 1000 times steeper across than along.
  Gradient descent zig-zags between the steep walls and creeps along the floor.
- **The condition number** κ = (steepest curvature) / (flattest curvature) measures this. The
  bigger κ, the slower gradient descent.
- **Why Newton doesn't care:** it rescales the valley into a round bowl first.
- **Our barrier problem:** κ grows from 3×10⁵ to 5×10¹¹. Newton needs 179 iterations for
  three drones; gradient descent runs 29,154 and still ends far away (J = 1325 against the true
  89).

---

### B6. Equality constraints: moving along a rail

**Problem:** minimize f(x) subject to linear equations Ex = e. In our case these are
"arrive at the goal, at rest": 6 equations on the 720 accelerations.

**Analogy: a bead on a wire.** The equations confine you to a flat "wire" (a line, plane or
higher-dimensional flat). You can only move along it. There are two ways to handle that.

**Way 1, elimination (the null space).** Describe every point on the wire as
"one known point plus some movement along the wire": x = x₀ + N z.

- **x₀:** any one point satisfying the equations.
- **N:** the directions you can move without breaking them (EN = 0, the *null space* of E).
- **z:** your new, unconstrained variables. The equations hold automatically for every z.
- **Tiny example:** constraint x + y = 2, minimize x² + y².
  - **Parametrize:** x₀ = (1, 1) and the one free direction is (1, −1), so
    (x, y) = (1 + z, 1 − z).
  - **Objective:** (1 + z)² + (1 − z)² = 2 + 2z², minimized at z = 0, i.e. x = y = 1.
- **In the project:** 720 accelerations minus 6 equations leaves **714 free variables**
  (`ReducedProblem`). The positions and velocities are also eliminated, because physics makes
  them linear functions of the accelerations.

**Way 2, the KKT system.** Keep all the variables and add one multiplier per equation. Each
Newton step then solves one bigger linear system,
[[H, Eᵀ], [E, 0]] · [step; ν] = [−∇f; −(Ex − e)]. The bottom row forces the step to stay on
the wire.

- **Starting off the wire** ("infeasible start") is fine: because the equations are linear, a
  full step lands exactly on it.
- **In the project:** `solve_barrier_kkt` does this. It produces *the same iterates* as Way 1
  (60 iterations on drone 1, J agreeing to 1e-8), exactly as theory predicts. A good viva
  point.

---

### B7. Inequality constraints: the barrier (interior-point) method

**The problem:** our boxes and limits are thousands of inequalities (≤). Newton handles
unconstrained or equality-constrained problems. How do we handle "≤"?

**Analogy: an electric fence that gets stronger near the wire.** Replace each rule "stay
inside" with a repulsive force field that grows to infinity at the boundary. Then you can
use plain Newton, and the force keeps you strictly inside.

- **The force field** is the log barrier, −Σ log(slack). Slack is the distance to the fence,
  and log(slack) → −∞ as slack → 0.
- **What we minimize:** t · f(x) − Σ log(slackᵢ).
  - **Small t:** the fence dominates, so you sit safely in the middle.
  - **Large t:** the objective dominates, so you go close to the fences, where the true
    optimum usually is.

**Central path:** the sequence of minimizers as t grows. Follow it: solve for t = 1, use that
answer as the start for t = 10, then 100, and so on (t ← μt with μ = 10).

**Tiny example:** minimize x subject to x ≥ 1. The answer is obviously x = 1.

- **Barrier problem:** t·x − log(x − 1). Setting the derivative to zero gives
  t − 1/(x − 1) = 0, so **x = 1 + 1/t**.
  - t = 1 → x = 2
  - t = 10 → x = 1.1
  - t = 100 → x = 1.01
- **The pattern:** with one constraint (m = 1) the error is exactly 1/t = m/t.

**The m/t guarantee.** In general, at the barrier minimizer, f(x) − f* ≤ m/t (m = number of
constraints). The barrier's balance point hands you multipliers for free (λᵢ = 1/(t·slackᵢ)),
and duality (B2) turns them into this bound. So you know **exactly** when to stop: when m/t is
below the accuracy you want.

**Choosing μ (how fast t grows):**

- **Small μ:** many small, easy stages.
- **Big μ:** few stages, each needing more Newton steps.
- **Measured** on drone 1, for μ = 2 / 5 / 10 / 50 / 100: 108 / 65 / **60** / 63 / 66
  iterations. That U-shape is the textbook trade-off.

**Phase I: finding a starting point inside.**

- **Why:** the fence force needs a start strictly inside.
- **How:** we solve a small LP, "find the point with the largest distance to the nearest
  fence" (the Chebyshev centre).
- **If even the best distance is ≤ 0:** there is no inside at all, so the problem is
  infeasible. With a 180 s horizon this reports `no_interior`: the drone can't fly the route
  from rest to rest in that time within the speed and acceleration limits.

**Clarabel**, the solver we use, is a refined interior-point method built on exactly this
idea.

---

### B8. SCP: solving the non-convex hard problem

**Problem:** "stay 10 m apart" is non-convex (B1), so no convex solver accepts it directly.

**Idea: replace the round forbidden ball by a flat wall on the safe side.** Look at where the
two drones are now. Draw the direction n̂ from one to the other. Then require the next plan
to satisfy n̂ · (pᵢ − pⱼ) ≥ 10, which reads "the separation measured *along that direction*
is at least 10 m".

- **The wall is linear,** so it is allowed in a convex QP.
- **It is safe:** the true distance is always at least the distance along one direction (a
  ruler laid along one direction never reads more than the true length). So if the wall rule
  holds, the real rule holds too. This is an **inner approximation**.
- **Formally:** a convex function lies above its tangent (OPT6), so ‖d‖ ≥ n̂ᵀd.

**Tiny example (2-D).** The current gap is d = (6, 8), length 10, so n̂ = (0.6, 0.8). The
wall rule is 0.6 dₓ + 0.8 d_y ≥ 10.

| New gap d | Wall value | Wall says | True distance |
| --- | --- | --- | --- |
| (9, 9) | 12.6 | allowed | 12.7 ✓ |
| (8, 6) | 9.6 | rejected | 10.0 (actually fine) |

The wall sometimes rejects safe answers, but it never accepts unsafe ones. *Conservative but
safe.* After solving we redraw the wall from the new positions and repeat. That is the
"sequential" in SCP.

**The safety equipment around each step:**

- **Trust region (a leash):** the wall is only a good guess near the current plan, so limit
  each move to ρ metres (20 m to start).
  - **Step worked about as well as predicted** (ratio > 0.75): lengthen the leash.
  - **Step went badly** (less than 10 % of the predicted improvement): reject it and shorten
    the leash.
- **Slack (an emergency overdraft):** if the rules can't all be met this round, allow a
  violation s ≥ 0 but charge a huge penalty for it, so the QP always has an answer. If
  violation persists, the penalty is multiplied by 10.
- **Refinement (checking between photos):** we enforce the wall at sample times. After each
  solve, the exact checker (C5) finds the true closest moment between samples. If that moment
  is too close, it is added as a new sample.

**Honest limitation:** SCP finds a good *local* answer, not a proven global one. No practical
method guarantees global optimality for non-convex problems like this. We can still say it is
within **0.025 %** of a proven lower bound (the independent problem with the same timing,
which has fewer rules, so it can only be cheaper).

**Re-timing: when no wall helps.** Two drones in the same 10 m-wide corridor at the same
moment *cannot* be 10 m apart, whatever the walls. SCP got stuck at 6.98 m. The fix was to
delay one drone's launch, like letting one car go through a narrow bridge first. Delaying
drone 3 by 16 s worked.

---

### B9. LP and simplex: the minimum you need

- **LP:** a linear objective with linear rules. The allowed region is a polyhedron (a gem
  shape), and **the best answer is always at a corner**. Think of rolling a gem on a table:
  it rests on a corner or an edge, never balanced in the middle of a face.
- **Simplex:** walk from corner to neighbouring corner, always downhill, until no neighbour
  is better.
- **Where an LP appears here:** only in Phase I (B7), "find the most central point".
- **Why the easy problem isn't an LP:** our objective is squared (curved), not linear. A
  linear-cost version (Σ|a|, fuel-like) would be an LP, but it gives jerky bang-bang flight,
  while squares give smooth flight.

---

## Part C in plain words: what the code does, start to finish

One run of `python scripts/solve_corridors.py` and then `solve_coordinated.py`. Think of it as
an assembly line: **map → buildings → safe tubes → easy plan → check → hard plan → check
→ report.** For exact file and line numbers, see the same section of
[viva-guide.md](viva-guide.md).

### C1. From GPS to metres (`data.py`)

GPS gives degrees of latitude and longitude, which are awkward for physics. We convert to a
flat local map in **metres**, with the depot at (0, 0), x east, y north and z up (UTM
projection). Over 2 km the Earth's curvature doesn't matter.

**Picking customers:** three real stops from one real Amazon route, each 0.6–1.8 km away and
at least 150 m apart, ranked by how many buildings the straight line crosses (so the buildings
actually matter). We got LY, HT and EN.

### C2. Buildings (`geometry.py`)

OpenStreetMap gives building outlines. Each becomes a block (an extruded polygon):

- **Height known:** use the `height` tag.
- **Floors known:** floors × 3 m.
- **Otherwise unknown:** 191 buildings. We assume 20 m and let you edit them in the viewer.

### C3. Safe tubes (`planning.py`)

**Analogy: laying a chain of transparent boxes through the city, like a tunnel made of
overlapping glass bricks, and promising the drone stays inside the bricks.**

1. **Fatten every building by 3 m** horizontally (a safety margin).
2. **Pick takeoff and landing pads:** clear ground near the depot and near each customer, at
   least 10 m from each other. The depot is inside a warehouse, so pads sit about 50 m away.
3. **Find a rough route:** the shortest path around the buildings that are too tall to fly
   over (anything above 6 m blocks the 8 m transit floor once you add the 2 m vertical
   margin). It is found with A* on a graph of building corners, like a person walking around
   blocks.
4. **Put a box around each straight piece of that route:** at most 10 m wide (half-width
   ≤ 5 m), at 8–12 m height, plus a tall thin box for takeoff and one for landing.
5. **Check every box** against every fattened building.
6. **Decide the timetable before optimizing:** which of the 240 time steps the drone spends
   in which box (at least 6 each, the rest by length).
   - **Why fix it first:** if the optimizer also chose the boxes, it would be making yes/no
     choices, which is non-convex. Fixing the timetable keeps the easy problem convex.

### C4. The easy plan (`solvers.build_drone_qp`)

For each drone separately:

- **Variables:** position and velocity at 241 instants, and acceleration over 240 one-second
  intervals.
- **Physics:** the next position and velocity follow exactly from the current ones plus
  constant acceleration (the school formula s = ut + ½at²).
- **Rules:** start and end at rest on the pads; |speed| ≤ 10 m/s and |acceleration| ≤ 3 m/s²
  on each axis.
- **The "stay in the box" trick:**
  - **The path within one second is a curve:** a parabola, from constant acceleration.
    Checking only the two ends isn't enough, because the curve could bulge out of the box in
    the middle.
  - **The fix:** the curve is a *quadratic Bézier curve*, which always stays inside the
    triangle of its three control points (the start, the end and one point in the middle that
    sets the bend).
  - **So:** if all three control points are in the convex box, the whole curve is.
  - **Analogy:** a rubber band stretched around three pins encloses the curve. Keep the pins
    in the box and the curve can't escape. This is the convex-hull property from your
    midsem topic.
- **Objective:** minimize total squared acceleration. Clarabel solves each QP in a fraction
  of a second.

**Result:** each drone's plan is optimal on its own, but two drones pass 1.95 m apart near
the depot.

### C5. The checker (`verification.verify`)

**Analogy: a building inspector who doesn't trust the builder.** It takes only the saved
numbers and re-checks everything from scratch.

- **Physics:** do the positions really follow from the accelerations? (The errors are about
  10⁻¹² m.)
- **Rules:** are the limits, pads and boxes all respected?
- **Closest approach between two drones, exactly:**
  - **Distance is a quartic:** within one second each drone moves along a parabola, so the
    squared distance between them is a degree-4 polynomial in time.
  - **Its minimum** is at an end of the second or where its derivative (a cubic) is zero, and
    cubic roots can be computed exactly.
  - **So no near miss can hide** between time samples.
  - **Analogy:** instead of checking two cars' positions once a second, you solve for the
    exact moment they're closest.

### C6. The optimality proof (`verification.kkt_certificate`)

This is the KKT check from B3, applied to the saved answer:

1. Find which rules are tight (slack under 10⁻³).
2. Find fence pushes (λ ≥ 0) that best balance the objective's pull.
3. Confirm the forces balance (stationarity), no rule is broken, and the leftover gap is tiny.

If all pass, the answer is proven globally optimal, independently of the solver.

### C7. The hand-written solvers (`descent.py`)

These are the course methods, written from scratch, solving the same easy problem:

- **`ReducedProblem`:** B6's elimination. Physics and endpoint equations are built in, leaving
  714 free numbers and only "≤" rules.
- **`phase_one`:** B7's Phase I. It finds the most central starting point.
- **`_center`:** minimizes t·J − Σ log(slack) with Newton (B5), gradient descent or coordinate
  descent (one variable at a time).
- **`solve_barrier`:** B7's outer loop, multiplying t by 10 until the m/t bound is tiny.
- **`solve_barrier_kkt`:** B6's KKT-system route (same answer).
- **`solve_active_set`:** B4's method.

**Takeaway:** our Newton barrier matches Clarabel exactly (gap 0.0000 %), which shows we
understand what the commercial-grade solver is doing inside.

### C8. The hard plan (`scp.solve_scp`)

B8 in action:

1. Start from the easy plans.
2. Find the moments when any two drones are within 15 m (10 m plus a 5 m buffer). Those are
   the sample times.
3. Build one big QP with **all** drones' easy rules, plus a safe wall at each sample time, a
   leash, and penalized slack.
4. Solve it. Compare the real improvement with the predicted one, then accept or reject and
   lengthen or shorten the leash.
5. Run the exact checker. Add any too-close moment between samples, then repeat.
6. Stop when every pair is at least 10 m apart at every instant, no slack is used, and the
   plan has stopped changing.
7. If separation stops improving even with a huge penalty, give up on this timetable early.
   That saves time.

### C9. Re-timing (`scp.coordinate`)

If SCP can't separate the drones under the current timetable, try delaying the launch of
each drone involved in a conflict by 2, 4, 8 or 16 s.

- **How a delay is made:** the drone spends more time steps waiting in its takeoff box,
  taken from its longest transit boxes, so it still lands on time at 240 s.
- **How many tries:** 12 for three drones (3 drones × 4 delays), run in parallel.
- **Which one wins:** the cheapest that passes the checker. That was drone 3, 16 s later.

### C10. The final report (`experiments.py`)

**Price of realism** = (coordinated cost − independent cost with the same timetable) ÷
independent cost, as a percentage.

- **Why "same timetable":** the delay alone changes the independent cost (89.12 → 88.80).
  Comparing like with like isolates the cost of keeping the drones apart.
- **Result:** 88.8259 against 88.8042, so **+0.025 %**. Safety was almost free here.
  - **Five drones:** +2.6 %.
  - **20 m separation:** +14.8 %, because the boxes are at most 10 m wide and the drones
    must work hard to get that far apart.

---

## If you only remember five pictures

1. **Bowl vs mountain range:** convex means one bottom, so a local answer is the global one.
2. **Fines and prices:** a multiplier is how much a rule costs. A loose rule costs zero.
3. **Ball against fences:** at the optimum, the fence pushes cancel the downhill pull (KKT).
4. **Fit a bowl and jump:** Newton. **Electric fence:** barrier. **Bead on a wire:**
   equality constraints.
5. **Flat wall on the safe side, with a leash:** SCP. Redraw the wall each round, and never
   accept an unsafe answer.
