# Mock viva: the likely sequence of questions

A previous team (a different project, an LP/MILP one) reported this order: problem statement, the
methods used, show the data set, write the objective on the board, prove its class, a
related-concept question (MILP and rounding), how the solution is measured, what the model does
not consider, how the performance was compared, and a last question about two solutions that look
the same.

The exact questions will differ for this project, but the shape is likely to repeat. This file is
that sequence with answers for Safe Skies. Use it as a timed run-through with a teammate.

Companion files: [board-formulation.md](board-formulation.md) (the maths on a board),
[viva-project-qa.md](viva-project-qa.md) (data, methods, problems faced),
[viva-guide.md](viva-guide.md) (theory and code), [viewer.md](viewer.md) (live demo).

---

## 1. "Introduce the problem."

Use the 30-second version in [viva-project-qa.md](viva-project-qa.md#1-the-overall-idea-in-30-seconds):
several delivery drones leave one depot for real customers; planned independently, their paths can
pass 1.95 m apart; we plan paths at least 10 m apart at every instant with as little control effort
as possible, and measure what that safety costs.

## 2. "How did you solve it? Which methods?"

Name the methods you actually used, each with a one-line reason.

| Method | Why |
| --- | --- |
| Clarabel (interior-point QP) | The production solver and the reference answer. |
| Log-barrier method with Newton (from scratch, `descent.py`) | A course method; it converged in 179 iterations. |
| Gradient descent (from scratch) | A comparison; it failed to converge in 29,154 iterations because the Hessian is badly conditioned (κ up to $5\times10^{11}$). |
| Coordinate descent (from scratch) | Another course method, used for comparison. |
| Sequential convex programming (SCP) | Handles the non-convex collision constraint by solving a convex QP repeatedly. |

Then the two checks: the **KKT certificate** (proves the easy solution is globally optimal) and the
**continuous-time verifier** (checks the real path between samples).

Be ready to say which parts you wrote yourself (`descent.py`, `scp.py`) and which come from a
library (Clarabel, CVXPY, Shapely).

## 3. "Show the data."

Have these open before you start:

- `data/processed/dla5-urban-n3/instance.json`: the three stops (latitude, longitude, metres from the depot).
- `data/processed/dla5-urban-n3/candidate-audit.json`: the 46 candidate stops and their building counts.
- The viewer (or the building-map figure): the 1,510 buildings, coloured by height source.

Facts to say: 9,164 Amazon routes (depot DLA5); 3 stops (LY, HT, EN) at 1,640 / 1,092 / 1,563 m
straight-line; 1,510 OSM buildings (728 measured, 591 from floors × 3 m, 191 unknown, assumed
20 m). Details: [viva-project-qa.md](viva-project-qa.md#2-the-data-what-how-why).

## 4. "Write the objective function on the board."

Use [board-formulation.md](board-formulation.md). Write the notation first, then dynamics, limits,
corridors, and finally

$$J = \sum_{i=1}^{N} \sum_{k=0}^{K-1} \Delta t\, \|u_i[k]\|_2^2 .$$

## 5. "Prove that this is an LP." (the trap)

**It is not an LP, it is a QP.** Say that first, then prove convexity:

> "The objective is a convex quadratic: its Hessian is $2\Delta t\, I \succ 0$ in $u$. The dynamics
> and boundary conditions are linear equalities. The velocity and acceleration limits are boxes and
> the corridor cells are $Ax \le b$, all linear inequalities. So it is a convex QP, and any local
> minimum is the global one. It would be an LP only with an $\ell_1$ effort, $\sum |u|$."

Do not agree to "LP" just because the examiner said it. If they push: the *constraints* are all
linear, which is the part that matches an LP; the *objective* is quadratic.

## 6. "What is MILP? Why didn't you use it?" (and "what is rounding?")

> "Mixed-integer linear programming has some integer variables. Collision avoidance is an
> either-or: for each pair and each time, drone $i$ is above, below, left or right of drone $j$,
> and each choice needs a binary variable. For 3 drones, 3 pairs, 240 steps and about 6 choices
> that is thousands of binaries (my estimate, not measured), and branch-and-bound can blow up
> exponentially. We used SCP instead: no binaries, a convex QP per iteration, fast, but only a
> local optimum."

Randomized rounding: relax the integer variables to $[0,1]$, solve the easier LP, then round
(randomly, with probability equal to the fractional value) and repair. We did not use it, so say
so if asked whether you did.

## 7. "How do you measure how good the solution is?"

The **price of realism**:

$$\text{PoR} = \frac{J_{\text{coordinated}} - J_{\text{independent, same timing}}}{J_{\text{independent, same timing}}} \times 100\,\% .$$

+0.025 % for 3 drones, +2.6 % for 5 drones, +14.8 % at $D_{\text{safe}} = 20$ m. Explain why the
baseline has the *same timing* (see [viva-guide.md](viva-guide.md), Part D). Also quote the
verifier's closest-pair numbers: 1.95 m independent, 10.00 m coordinated.

## 8. "What don't you consider?"

Wind; battery (the effort is a proxy, not energy); flat terrain; point-mass drones; moving
obstacles; no-fly zones; fixed stop-to-drone assignment; the 191 assumed heights; illustrative
(not vehicle) speed and acceleration limits.

For a "what if it gets too crowded or too hard" question: when a case cannot be solved, the code
reports **infeasible** instead of inventing a path. Examples: horizons of 180 s and 210 s; the
$D_{\text{safe}} = 20$ m case, where the price jumps to +14.8 % because the corridors are narrower
than the separation.

## 9. "How do the hard and easy problems differ computationally?"

| | Easy (independent) | Hard (coordinated) |
| --- | --- | --- |
| Problem | $N$ separate convex QPs | One joint problem with the pairwise constraint, non-convex |
| Size | About 714 variables and 7,170 inequalities per drone | The joint QP over all drones plus the extra cuts |
| Method | One interior-point solve each | SCP: repeat a joint QP until the slack is zero (5 iterations in the selected run), for up to 12 launch-delay candidates |
| Time | About 0.4 s | About 50 s |
| Guarantee | Global optimum, with a KKT certificate | A local optimum, verified feasible |

## 10. "How did you compare performance?"

Show the results table in [results.md](results.md) and one figure: figure 03 (separation over time,
independent versus coordinated) or 06 (price of realism versus $D_{\text{safe}}$, fleet size and
horizon). For the solver comparison: Newton 179 iterations against gradient descent 29,154.

## 11. "Your hard and easy solutions have almost the same cost. How do they differ?" (the second trap)

> "The cost is almost identical, 89.12 against 88.83, but that number hides the difference. The
> easy solution has two drones 1.95 m apart, so it is unsafe. The hard one keeps every pair at
> least 10 m apart, verified in continuous time, for 0.025 % extra cost. Drone 3 also launches
> 16 s later. The objective value does not show feasibility."

---

## How to practise

1. Do a timed run-through with a teammate asking these in order, and have them interrupt you.
2. Say answers 5 and 11 aloud until they are automatic; those are the two where a slip would hurt.
3. Write section 4 on a real board or paper from memory, then explain it aloud while you write.
4. Open the three data files and the viewer once, so nothing has to be searched for in the room.
