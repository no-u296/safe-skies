"""Course-method solvers for the easy problem: log-barrier with gradient descent or Newton.

The easy problem of one drone is the convex QP built by `solvers.build_drone_qp`. Here it is
solved without a modeling layer, in the way the course teaches it:

1. **Eliminate the dynamics.** With rest-to-rest boundary velocities, position and velocity
   are linear in the accelerations a (flattened step-major, axis-minor):
   v_k = dt sum_{i<k} a_i and p_k = p_0 + sum_{i<k} dt^2 (k-i-1/2) a_i  (exact).
2. **Eliminate the endpoint equalities** (v_T = 0, p_T = goal) with a particular solution a0
   and an orthonormal null-space basis N:  a = a0 + N z.  Then a0 is orthogonal to N, so
   J(z) = dt (|a0|^2 + |z|^2): the objective is a scaled identity quadratic in z.
3. **Inequalities** (component limits, altitude/corridor halfspaces on the same Bezier
   control points as the QP, so a point inside certifies the whole arc) become G z <= h.
   Rows are normalized, which leaves the barrier unchanged up to a constant.
   Rows that do not depend on z (fixed endpoints, e.g. the pad on the ground) are dropped
   after checking that they hold.
4. **Phase I.** A strictly feasible start is found by maximizing the smallest row slack
   (a Chebyshev-center LP, solved with scipy's HiGHS). It fails loudly if no interior exists.
5. **Barrier method.** Minimize t J(z) - sum log(h - G z) for increasing t (t <- mu t), with
   the centering step done by backtracking gradient descent or by Newton's method. At a
   centered point J - J* <= m / t, so the stopping rule is a duality-gap bound.

The result is a trajectory in the same format as `solvers.solve_independent`, so it goes
through the same independent verifier. A run that hits its iteration budget is reported as
`iteration_limit` (still strictly feasible, but not proven near-optimal).
"""

import time

import numpy as np
from scipy.linalg import null_space
from scipy.optimize import linprog

METHODS = ("newton", "gradient")

DEFAULTS = {"t0": None, "mu": 10.0, "gap_tolerance": 1e-5, "newton_tolerance": 1e-10,
            "gradient_tolerance": 1e-4, "max_newton_iterations": 60,
            "max_gradient_iterations": 5000, "max_stages": 40}


class BarrierError(ValueError):
    """The reduced problem has no strictly feasible point or invalid input."""


def response_matrices(steps, dt):
    """Lp, Lv of shape (steps+1, steps): rest-start position/velocity response to a."""
    k = np.arange(steps+1)[:, None]
    i = np.arange(steps)[None, :]
    velocity = np.where(i < k, dt, 0.0)
    position = np.where(i < k, dt**2*(k-i-0.5), 0.0)
    return position, velocity


def _spatial_rows(control, halfspaces, rhs, origin):
    """Rows of halfspaces A c <= b where c_k = origin + control[k] @ a (per axis).

    Returns (G, h) with G[(k, r), 3 i + axis] = control[k, i] A[r, axis].
    """
    count, steps = control.shape
    matrix = np.einsum("ki,ra->kria", control, halfspaces).reshape(-1, 3*steps)
    offset = np.broadcast_to(rhs-halfspaces@origin, (count, len(rhs))).reshape(-1)
    return matrix, offset


def _inequalities(scenario, corridor, drone, position, velocity):
    cfg = scenario["config"]
    steps, dt = cfg["intervals"], scenario["dt_s"]
    start = np.asarray(scenario["starts_m"][drone], float)
    blocks = []
    if corridor.get("kind") == "fixed_convex_cell_chains":
        ids = np.array(corridor["interval_cell_ids"][drone])
        for index, cell in enumerate(corridor["drone_cells"][drone]):
            knots = np.flatnonzero(ids == index)
            matrix, rhs = np.array(cell["A"], float), np.array(cell["b"], float)
            for control in (position[knots], position[knots+1],
                            position[knots]+0.5*dt*velocity[knots]):
                blocks.append(_spatial_rows(control, matrix, rhs, start))
    else:
        matrix = np.vstack((np.eye(3), -np.eye(3)))
        rhs = np.r_[corridor["upper_m"], -np.asarray(corridor["lower_m"], float)]
        for control in (position, position[:-1]+0.5*dt*velocity[:-1]):
            blocks.append(_spatial_rows(control, matrix, rhs, start))
    box = np.vstack((np.eye(3), -np.eye(3)))
    blocks.append(_spatial_rows(velocity, box, np.full(6, cfg["velocity_component_limit_m_s"]),
                                np.zeros(3)))
    identity = np.eye(3*steps)
    blocks.append((np.vstack((identity, -identity)),
                   np.full(6*steps, cfg["acceleration_component_limit_m_s2"])))
    return np.vstack([b[0] for b in blocks]), np.concatenate([b[1] for b in blocks])


class ReducedProblem:
    """min dt(|a0|^2 + |z|^2) subject to G z <= h, for one drone."""

    def __init__(self, scenario, corridor, drone):
        cfg = scenario["config"]
        self.steps, self.dt = cfg["intervals"], scenario["dt_s"]
        self.start = np.asarray(scenario["starts_m"][drone], float)
        self.goal = np.asarray(scenario["goals_m"][drone], float)
        position, velocity = response_matrices(self.steps, self.dt)
        self.position, self.velocity = position, velocity
        n = 3*self.steps
        equality = np.zeros((6, n))
        for axis in range(3):
            equality[axis, axis::3] = velocity[-1]
            equality[3+axis, axis::3] = position[-1]
        target = np.r_[np.zeros(3), self.goal-self.start]
        self.a0 = equality.T@np.linalg.solve(equality@equality.T, target)
        self.basis = null_space(equality)
        full, rhs = _inequalities(scenario, corridor, drone, position, velocity)
        matrix = full@self.basis
        slack = rhs-full@self.a0
        norm = np.linalg.norm(matrix, axis=1)
        constant = norm <= 1e-9*np.maximum(1.0, np.linalg.norm(full, axis=1))
        if np.any(slack[constant] < -1e-7):
            raise BarrierError("A constraint on a fixed endpoint or state is violated")
        self.G = matrix[~constant]/norm[~constant, None]
        self.h = slack[~constant]/norm[~constant]
        self.dropped_constant_rows = int(constant.sum())
        self.scale = 2*self.dt  # Hessian of J(z) = dt |z|^2 + const

    @property
    def rows(self):
        return self.G.shape[0]

    @property
    def variables(self):
        return self.G.shape[1]

    def objective(self, z):
        return float(self.dt*(self.a0@self.a0+z@z))

    def accelerations(self, z):
        return (self.a0+self.basis@z).reshape(self.steps, 3)

    def phase_one(self):
        """Interior start z0 with the largest minimal normalized slack s (LP)."""
        count, n = self.G.shape
        cost = np.zeros(n+1)
        cost[-1] = -1.0
        result = linprog(cost, A_ub=np.hstack((self.G, np.ones((count, 1)))), b_ub=self.h,
                         bounds=[(None, None)]*n+[(None, 1.0)], method="highs")
        if result.status != 0 or result.x[-1] <= 1e-9:
            raise BarrierError("No strictly feasible point: limits, corridor and horizon leave "
                               "the feasible set without an interior (try a longer horizon)")
        return result.x[:n], float(result.x[-1])

    def trajectory(self, z):
        a = self.accelerations(z)
        flat = a.reshape(-1)
        p = self.start+(self.position@flat.reshape(self.steps, 3))
        v = self.velocity@a
        return p, v, a


def _center(problem, z, t, method, options, log, stage):
    """Minimize F_t(z) = t J(z) - sum log(h - G z) from a strictly feasible z."""
    G, h, c = problem.G, problem.h, problem.scale

    def value(point, residual):
        return t*problem.objective(point)-float(np.sum(np.log(residual)))

    iterations, converged, alpha = 0, False, 1.0
    limit = (options["max_newton_iterations"] if method == "newton"
             else options["max_gradient_iterations"])
    while iterations < limit:
        residual = h-G@z
        inverse = 1.0/residual
        gradient = t*c*z+G.T@inverse
        F = value(z, residual)
        if method == "newton":
            hessian = (G.T*(inverse*inverse))@G
            hessian[np.diag_indices_from(hessian)] += t*c
            step = -np.linalg.solve(hessian, gradient)
            decrement = float(-gradient@step)
            if decrement/2 <= options["newton_tolerance"]*max(1.0, abs(F)):
                converged = True
                break
            alpha = 1.0
        else:
            step = -gradient
            decrement = float(gradient@gradient)
            if np.sqrt(decrement) <= options["gradient_tolerance"]*t*c*max(1.0, np.linalg.norm(z)):
                converged = True
                break
            alpha = min(1.0, 2*alpha)
        slope = float(gradient@step)
        while True:  # stay interior, then Armijo sufficient decrease
            candidate = z+alpha*step
            new_residual = h-G@candidate
            if np.all(new_residual > 0):
                new_F = value(candidate, new_residual)
                if new_F <= F+0.25*alpha*slope+1e-13*abs(F):
                    break
            alpha *= 0.5
            if alpha < 1e-16:
                return z, iterations, True  # no further progress possible in floating point
        z = candidate
        iterations += 1
        log["iteration"].append(log["iteration"][-1]+1 if log["iteration"] else 1)
        log["objective"].append(problem.objective(z))
        log["t"].append(t)
        log["stage"].append(stage)
    return z, iterations, converged


def solve_barrier(problem, method="newton", **overrides):
    """Barrier method on one reduced problem. Returns (z, record)."""
    if method not in METHODS:
        raise ValueError(f"method must be one of {METHODS}")
    options = {**DEFAULTS, **overrides}
    started = time.perf_counter()
    z, slack = problem.phase_one()
    m = problem.rows
    t = options["t0"] if options["t0"] is not None else m/max(problem.objective(z), 1e-9)
    log = {"iteration": [], "objective": [], "t": [], "stage": []}
    total, stages, all_converged = 0, 0, True
    while True:
        z, used, converged = _center(problem, z, t, method, options, log, stages)
        total += used
        all_converged &= converged
        stages += 1
        objective = problem.objective(z)
        gap = m/t
        if gap <= options["gap_tolerance"]*max(1.0, objective) or stages >= options["max_stages"]:
            break
        t *= options["mu"]
    reached = gap <= options["gap_tolerance"]*max(1.0, objective)
    record = {"method": method, "status": "optimal" if reached and all_converged
              else "iteration_limit", "objective": objective, "duality_gap_bound": gap,
              "iterations": total, "outer_stages": stages, "variables": problem.variables,
              "constraints": m, "dropped_constant_rows": problem.dropped_constant_rows,
              "phase1_min_slack": slack, "all_centering_converged": bool(all_converged),
              "wall_time_s": time.perf_counter()-started, "trace": log}
    return z, record


def solve_easy_barrier(scenario, corridor, method="newton", **options):
    """Independent per-drone solves by log-barrier; mirrors `solvers.solve_independent`.

    Returns (trajectory or None, records). A BarrierError (no interior point) is recorded
    with status "no_interior" and no trajectory, never a fabricated one.
    """
    steps, dt = scenario["config"]["intervals"], scenario["dt_s"]
    positions, velocities, accelerations, records = [], [], [], []
    for drone in range(len(scenario["starts_m"])):
        try:
            problem = ReducedProblem(scenario, corridor, drone)
            z, record = solve_barrier(problem, method, **options)
        except BarrierError as error:
            records.append({"method": method, "status": "no_interior", "objective": None,
                            "error": str(error)})
            return None, records
        p, v, a = problem.trajectory(z)
        records.append(record)
        positions.append(p)
        velocities.append(v)
        accelerations.append(a)
    return {"time_s": np.arange(steps+1)*dt, "position_m": np.array(positions),
            "velocity_m_s": np.array(velocities),
            "acceleration_m_s2": np.array(accelerations)}, records
