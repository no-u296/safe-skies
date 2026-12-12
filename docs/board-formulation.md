# The formulation on a board

If you are asked to "write the mathematical formulation", write **this**, top to bottom. It is the
same model as [formulation.md](formulation.md), cut down to what fits on a board in about
five minutes. Practise writing it from memory three times, then once while explaining aloud.

Say the sentence in *italics* as you write each block.

---

## Notation (write first, in a corner)

- $N$ drones, $i = 1, \dots, N$.
- Horizon $T = 240$ s, $K = 240$ intervals, step $\Delta t = T/K = 1$ s.
- $p_i[k],\ v_i[k] \in \mathbb{R}^3$: position and velocity of drone $i$ at time $t_k = k\,\Delta t$ ($x$ east, $y$ north, $z$ up).
- $u_i[k] \in \mathbb{R}^3$: acceleration, held constant on $[t_k, t_{k+1}]$. **This is the decision variable (the control).**

## 1. Dynamics

*"Each drone is a point mass; I control its acceleration."*

$$p_i[k+1] = p_i[k] + \Delta t\, v_i[k] + \tfrac{1}{2}\Delta t^2\, u_i[k], \qquad v_i[k+1] = v_i[k] + \Delta t\, u_i[k], \qquad k = 0, \dots, K-1$$

*Exact for constant acceleration, so these are linear equalities, not an approximation.*

## 2. Boundary conditions and limits

*"Start and end at rest on the ground pads, within physical limits."*

$$p_i[0] = p_{i,\text{start}}, \qquad p_i[K] = p_{i,\text{goal}}, \qquad v_i[0] = v_i[K] = 0$$

$$\|v_i[k]\|_\infty \le v_{\max} = 10\ \text{m/s}, \qquad \|u_i[k]\|_\infty \le u_{\max} = 3\ \text{m/s}^2$$

*Box limits per axis, so they are linear inequalities.*

## 3. Obstacles

*"Buildings are avoided by staying inside a chain of convex boxes."*

$$c \in \mathcal{C}_{i,m(k)} = \{\, x : A_{i,m}\, x \le b_{i,m} \,\}, \quad c \in \{p_i[k], p_i[k]+\tfrac{\Delta t}{2}v_i[k], p_i[k+1]\}$$

*Each interval $k$ is assigned, before optimizing, to a convex prism $\mathcal{C}$ that avoids every
building (3 m horizontal inflation and normally 2 m vertical clearance; owning-roof contact is excepted). Staying inside a convex set is a linear constraint. Inside an interval
the position is a Bézier curve with control points $p_i[k]$, $p_i[k] + \tfrac{\Delta t}{2} v_i[k]$ and
$p_i[k+1]$; if those three points are in $\mathcal{C}$, the whole arc is.*

## 4. EASY problem

*"Without the other drones, this is a convex QP per drone."*

$$\min \quad J = \sum_{i=1}^{N} \sum_{k=0}^{K-1} \Delta t\, \|u_i[k]\|_2^2 \qquad \text{subject to (1), (2), (3)}$$

*Convex quadratic objective, linear constraints: any local optimum is global. Solved with an
interior-point solver (Clarabel) and by our own barrier + Newton method.*

If asked how it is solved from scratch, the barrier objective is

$$\phi_t(w) = t\, J(w) - \sum_r \log\!\big(-g_r(w)\big),$$

increase $t$, and take Newton steps.

## 5. HARD problem

*"Add the coupling between drones, and it stops being convex."*

$$\|p_i(t) - p_j(t)\|_2 \ge D_{\text{safe}} = 10\ \text{m} \qquad \forall\, i < j,\ \ \forall\, t \in [0, T]$$

*The feasible set is the outside of a ball, which is not convex. Solve (4) plus this.*

## 6. SCP

*"Linearize the separation around the current paths and re-solve."*

Around the current paths $\hat p$ (iteration $\ell$), at sample times $\tau$, define the unit direction between the drones:

$$\hat n_{ij}(\tau) = \frac{\hat p_i(\tau) - \hat p_j(\tau)}{\|\hat p_i(\tau) - \hat p_j(\tau)\|_2}$$

Replace the hard constraint by a halfspace cut with slack $s_{ij}(\tau)$, and add a trust region:

$$\hat n_{ij}(\tau)^\top \big(p_i(\tau) - p_j(\tau)\big) + s_{ij}(\tau) \ge D_{\text{safe}}, \qquad s_{ij}(\tau) \ge 0$$

$$\|p_i[k] - \hat p_i[k]\|_\infty \le \rho$$

$$\min \quad J + \lambda \sum_{i<j,\,\tau} s_{ij}(\tau) \qquad (\lambda = 1000)$$

*Because $\hat n^\top d \le \|d\|$ for any $d$, a cut with zero slack guarantees the true constraint: it
is a conservative approximation. Slack relaxes separation; the penalty encourages it to approach zero.
The trust region keeps us where the linearization is valid. Repeat until the slack is zero and the
paths settle, then verify the entire continuous motion. This provides a feasible candidate, without an optimality guarantee.*

If SCP fails under the current schedule, try retiming a drone's launch by $\delta \in \{2, 4, 8, 16\}$ s.

## 7. Price of realism

*"What safety costs."*

$$\text{PoR} = \frac{J_{\text{coordinated}} - J_{\text{independent, same timing}}}{J_{\text{independent, same timing}}} \times 100\%$$

*Result: 88.8259 against 88.8042, so $+0.025\,\%$.*

---

## If they stop you and ask

| They ask | One-line answer |
| --- | --- |
| Which variables? | The accelerations $u$; positions and velocities follow from them linearly. |
| Is the easy problem convex? Why? | Convex quadratic objective, and every constraint is linear (dynamics, boxes, halfspaces). |
| Why is the hard one not convex? | The pairwise distance $\ge 10$ m is the outside of a ball. |
| Why linearize that way? | The halfspace along $\hat n$ lies inside the true feasible region, so satisfying it guarantees the real constraint. |
| Why the slack? | Without it a linearized QP can be infeasible and SCP would stop; the penalty encourages zero slack, without guaranteeing convergence. |
| What is the trust region for? | The linearization is only good near the current path. |
| Is it the global optimum? | Exact KKT certifies the convex easy problem; the code checks numerical tolerances. SCP has no optimality guarantee. |
| How many variables and constraints? | After eliminating the dynamics: 714 variables and 7,170 inequalities per drone. |

## Writing tips

- Write the notation first; examiners follow better when symbols are defined before use.
- Draw one small picture next to block 5: a forbidden displacement ball of radius 10 m and a supporting halfspace.
- If you forget a coefficient, say what it means instead of freezing (for example, "the $\Delta t$ factor
  makes it an integral of the squared acceleration").
- If time is short, write blocks 1–4 only; they are the easy problem and the foundation.

Reported launch delays add time in a takeoff cell; they do not force stationary
waiting. Closest approach is computed from cubic stationary-point roots, with the
scenario tolerance applied. See [the report](../PROJECT_REPORT.md) for details.
