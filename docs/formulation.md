# Pipeline and mathematical formulation

Back to the [README](../README.md). Results are in [results.md](results.md); a guided
walkthrough of the theory and code is in [viva-guide.md](viva-guide.md).

## Pipeline

The pipeline converts raw geographic coordinates and building footprints into verified 3D trajectories through five modular stages:

1. **Geographic Projection & 3D Obstacle Reconstruction (`data.py`, `osm.py`, `geometry.py`):**
   - Filters real Amazon delivery routes (`merged_route_data.json.gz`, 9,164 unique routes) around depot `DLA5` (`33.9379° N, 117.2974° W`) and projects WGS84 latitude/longitude coordinates into UTM zone 11N (EPSG:32611), translated so the depot is the origin (local metres; flat ground, z up).
   - Reconstructs 1,510 3D building extrusions from OSM Overpass caches (`728` explicit `height` tags, `591` estimated from `building:levels × 3 m`, and `191` unknown-height buildings initialized to an editable `20 m` baseline).
2. **Surface Pad Selection & Convex Corridor Decomposition (`planning.py`):**
   - Searches for obstacle-free ground takeoff/landing pads near the depot and customer dropoffs (falling back to clear building rooftops only if ground space is unavailable).
   - Covers a visibility-graph (A\*) guide path with a chain of overlapping convex prisms $\mathcal{C}_{i,m}$ for each drone $i$: a narrow vertical takeoff prism, one prism per guide segment, oriented along that segment (6 halfspaces each, half-width ≤ 5 m, transit band 8–12 m), and a landing prism. Every prism is certified against all inflated buildings, using `3.0 m` horizontal inflation and a `2.0 m` vertical clearance policy. A terrace endpoint has a contact exception for its owning roof.
3. **Easy Problem — Convex Independent Trajectory Optimization (`solvers.py`, `descent.py`):**
   - Solves a decoupled minimum-control-effort Quadratic Program (QP) for each drone inside its assigned convex corridor chain, ignoring other drones.
   - Implemented both via interior-point/operator-splitting solvers (**Clarabel** and **OSQP** via CVXPY) and from scratch using custom **logarithmic-barrier methods with Newton's method and backtracking gradient descent**.
4. **Hard Problem — Non-Convex Coordinated Optimization (`scp.py`):**
   - Enforces pairwise minimum separation $\Vert{}p_i(t) - p_j(t)\Vert{}_2 \ge D_{\text{safe}}$ across all continuous times $t \in [0, T]$ using **Sequential Convex Programming (SCP)** with inner-approximation supporting-hyperplane linearizations, trust regions, soft-constraint slack penalties, between-knot sub-interval refinement, and staggered launch-delay retiming.
5. **Continuous-Time Verification & Interactive Visualization (`verification.py`, `viewer.py`, `visualization.py`):**
   - Audits every trajectory in continuous time between discrete knots by finding real roots of the cubic derivative of quartic squared distance for pairwise closest approach and checking box/obstacle containment.
   - Serves an offline local web application (<http://127.0.0.1:8765>) for 3D playback, conflict inspection, and live building-height sensitivity editing.

## Formulation

### Dynamics & Kinematic Constraints

Each drone $i \in \{1, \dots, N\}$ operates over a horizon $T$ divided into $K$ uniform intervals of step $\Delta t = T / K$. Under piecewise-constant acceleration controls $u_i[k] \in \mathbb{R}^3$, position $p_i[k] \in \mathbb{R}^3$ and velocity $v_i[k] \in \mathbb{R}^3$ evolve via exact double-integrator kinematics:

$$p_i[k+1] = p_i[k] + \Delta t\, v_i[k] + \frac{1}{2}\Delta t^2\, u_i[k], \qquad v_i[k+1] = v_i[k] + \Delta t\, u_i[k], \qquad k = 0, \dots, K-1$$

All trajectories satisfy:

- **Boundary Conditions:** Rest-to-rest takeoff and landing ($p_i[0] = p_{i,\text{start}}$, $p_i[K] = p_{i,\text{goal}}$, $v_i[0] = v_i[K] = 0$).
- **Velocity & Acceleration Limits:**  $\|v_i[k]\|_\infty \le v_{\max} = 10.0\text{ m/s}$ and  $\|u_i[k]\|_\infty \le u_{\max} = 3.0\text{ m/s}^2$.
- **Convex Corridor Containment:** Each interval  $k$ is assigned (before optimization) to a convex prism  $\mathcal{C}_{i, m(k)} = \{x : A_{i,m} x \le b_{i,m}\}$. On  $[t_k, t_{k+1}]$ the position is a quadratic Bézier curve with control points  $p_i[k]$,  $p_i[k] + \tfrac{\Delta t}{2} v_i[k]$ and  $p_i[k+1]$; all three are constrained to lie in  $\mathcal{C}_{i,m(k)}$. The curve lies in the convex hull of its control points, so this certifies the whole arc, not just the knots. (Constraining only the two knots would not: the arc can bulge out between them.)

### Easy Problem: Independent Convex QP

Ignoring inter-drone separation yields $N$ separable convex Quadratic Programs (strictly convex after eliminating the states) minimizing total squared-acceleration control effort:

$$\min_{\{p_i, v_i, u_i\}} \quad J = \sum_{i=1}^N \sum_{k=0}^{K-1} \Delta t\, \Vert{}u_i[k]\Vert{}_2^2 \quad \text{subject to dynamics, box limits, and all three Bézier controls in } \mathcal{C}_{i, m(k)}$$

In `src/safe_skies/descent.py`, this inequality-constrained QP is also solved from scratch by eliminating equality constraints onto the nullspace of the dynamics/boundary equations and minimizing the log-barrier objective $\phi_t(w) = t \cdot f(w) - \sum_{r} \log(-g_r(w))$ across barrier parameter updates $t \leftarrow \mu t$ using damped Newton steps versus backtracking gradient descent.

### Hard Problem: Coordinated Non-Convex SCP

Adding pairwise collision avoidance introduces non-convex distance constraints for all pairs $1 \le i < j \le N$:

$$\Vert{}p_i(t) - p_j(t)\Vert{}_2 \ge D_{\text{safe}} = 10.0\text{ m}, \qquad \forall t \in [0, T]$$

At SCP iteration $\ell$, around nominal trajectories $\hat{p}_i^{(\ell)}$, the separation constraint is replaced at a set of sample times $\tau$ (close knots, plus between-knot times added by the exact continuous check) by a conservative inner-approximation halfspace cut along the unit normal $\hat{n}_{ij}(\tau) = \frac{\hat{p}_i^{(\ell)}(\tau) - \hat{p}_j^{(\ell)}(\tau)}{\Vert{}\hat{p}_i^{(\ell)}(\tau) - \hat{p}_j^{(\ell)}(\tau)\Vert{}_2}$, with non-negative slack $s_{ij}(\tau) \ge 0$ (penalized in the merit) and an infinity-norm trust region $\Vert{}p_i[k] - \hat{p}_i^{(\ell)}[k]\Vert{}_\infty \le \rho^{(\ell)}$. Since $\hat{n}^\top d \le \Vert d \Vert$ for every $d$, zero slack implies the true constraint holds:

$$\hat{n}_{ij}(\tau)^\top \left(p_i(\tau) - p_j(\tau)\right) + s_{ij}(\tau) \ge D_{\text{safe}}, \qquad p_i(t_k+\tau) = p_i[k] + \tau v_i[k] + \tfrac{1}{2}\tau^2 u_i[k]$$

When SCP fails to find separated trajectories under the original cell timing, `coordinate()` searches staggered launch delays $\delta_i \in \{2, 4, 8, 16\}\text{ s}$ for drones in conflicting pairs (compounding greedily if one is not enough) and keeps the lowest-effort verified result. The **Price of Realism** compares against the independent solve **with the same timing**, so both sides share all constraints except inter-drone separation:

$$\text{Price of Realism (\%)} = \frac{J_{\text{coordinated}} - J_{\text{independent, same timing}}}{J_{\text{independent, same timing}}} \times 100\%$$

The comparison against the original-timing independent solve is also reported (`price_of_realism_vs_original_timing_pct`); it can be negative, because the original cell timing is a heuristic and re-timing alone can lower the independent optimum.

Retiming changes cell allocation, not the physical activation time: all drones remain
active for the full horizon, and a longer takeoff-cell allocation does not require
stationary waiting. SCP is heuristic; failure is not an infeasibility proof, and passing
verification establishes model feasibility rather than optimality. See
[PROJECT_REPORT.md](../PROJECT_REPORT.md) for algorithm settings and numerical limits.
