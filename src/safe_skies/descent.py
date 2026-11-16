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

METHODS = ("newton", "gradient", "coordinate")
LINE_SEARCHES = ("armijo", "wolfe", "none")

DEFAULTS = {"t0": None, "mu": 10.0, "gap_tolerance": 1e-5, "newton_tolerance": 1e-10,
            "gradient_tolerance": 1e-4, "max_newton_iterations": 60,
            "max_gradient_iterations": 5000, "max_stages": 40,
            "line_search": "armijo", "wolfe_curvature": 0.9, "record_condition": False}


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
        # Endpoint equalities E a = e (final velocity 0, final position = goal). Every
        # solution is a = a0 + N z: a0 the minimum-norm solution, N a null-space basis.
        self.E, self.e = equality, target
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
        # The same rows over the full accelerations a (same scaling, so the barrier on
        # {a : E a = e} is identical to the reduced one): G_full a <= h_full.
        self.G_full = full[~constant]/norm[~constant, None]
        self.h_full = rhs[~constant]/norm[~constant]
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
        return self.trajectory_from_accelerations(self.accelerations(z))

    def trajectory_from_accelerations(self, a):
        a = np.asarray(a, float).reshape(self.steps, 3)
        flat = a.reshape(-1)
        p = self.start+(self.position@flat.reshape(self.steps, 3))
        v = self.velocity@a
        return p, v, a


def _log(log, problem, z, t, stage, **extra):
    log["iteration"].append(log["iteration"][-1]+1 if log["iteration"] else 1)
    log["objective"].append(problem.objective(z))
    log["t"].append(t)
    log["stage"].append(stage)
    for key, value in extra.items():
        log.setdefault(key, []).append(value)


def _line_search(value, gradient_at, z, F, gradient, step, residual_at, alpha, options,
                 interior_only=False):
    """Step length along `step` that keeps the iterate strictly interior.

    "armijo": backtracking until sufficient decrease (c1 = 0.25), as in OPT4.
    "wolfe": weak Wolfe conditions (sufficient decrease and curvature c2) by bisection.
    interior_only (pure Newton): take the largest alpha <= 1 that stays interior.
    Returns (alpha, candidate) or (None, z) when no progress is possible.
    """
    slope = float(gradient@step)
    if interior_only:
        while alpha >= 1e-16:
            candidate = z+alpha*step
            if np.all(residual_at(candidate) > 0):
                return alpha, candidate
            alpha *= 0.5
        return None, z
    low, high = 0.0, np.inf
    for _ in range(200):
        candidate = z+alpha*step
        new_residual = residual_at(candidate)
        sufficient = False
        if np.all(new_residual > 0):
            sufficient = value(candidate, new_residual) <= F+0.25*alpha*slope+1e-13*abs(F)
        if not sufficient:
            high = alpha
        elif options["line_search"] == "wolfe" and \
                float(gradient_at(candidate, new_residual)@step) < options["wolfe_curvature"]*slope:
            low = alpha  # curvature condition fails: the step is too short
        else:
            return alpha, candidate
        alpha = 2*low if np.isinf(high) else 0.5*(low+high)
        if alpha < 1e-16:
            break
    return None, z


def _center(problem, z, t, method, options, log, stage):
    """Minimize F_t(z) = t J(z) - sum log(h - G z) from a strictly feasible z.

    Methods: Newton (stopping on the Newton decrement lambda^2/2), gradient descent and
    cyclic coordinate descent (one iteration = one sweep over all coordinates, each an exact
    1-D Newton step with backtracking). The log records the decrement (Newton) or the
    gradient norm (first-order methods) for convergence plots.
    """
    G, h, c = problem.G, problem.h, problem.scale

    def value(point, residual):
        return t*problem.objective(point)-float(np.sum(np.log(residual)))

    def gradient_at(point, residual):
        return t*c*point+G.T@(1.0/residual)

    def residual_at(point):
        return h-G@point

    iterations, converged, alpha = 0, False, 1.0
    limit = (options["max_newton_iterations"] if method == "newton"
             else options["max_gradient_iterations"])
    columns = np.asfortranarray(G) if method == "coordinate" else None
    while iterations < limit:
        residual = residual_at(z)
        inverse = 1.0/residual
        gradient = t*c*z+G.T@inverse
        F = value(z, residual)
        if method == "coordinate":
            norm = float(np.linalg.norm(gradient))
            if norm <= options["gradient_tolerance"]*t*c*max(1.0, np.linalg.norm(z)):
                converged = True
                break
            z, residual = z.copy(), residual.copy()
            for j in range(len(z)):  # exact 1-D Newton per coordinate, kept interior
                column = columns[:, j]
                inverse = 1.0/residual
                first = t*c*z[j]+float(column@inverse)
                second = t*c+float((column*column)@(inverse*inverse))
                delta = -first/second
                f0 = t*c*0.5*z[j]**2-float(np.sum(np.log(residual)))
                for _ in range(60):
                    trial = residual-delta*column
                    if np.all(trial > 0):
                        f1 = t*c*0.5*(z[j]+delta)**2-float(np.sum(np.log(trial)))
                        if f1 <= f0+0.25*delta*first:
                            z[j] += delta
                            residual = trial
                            break
                    delta *= 0.5
            iterations += 1
            _log(log, problem, z, t, stage, gradient_norm=norm)
            continue
        if method == "newton":
            # Hessian of F_t: barrier part G^T diag(1/s^2) G plus t * 2dt * I from J.
            hessian = (G.T*(inverse*inverse))@G
            hessian[np.diag_indices_from(hessian)] += t*c
            step = -np.linalg.solve(hessian, gradient)  # minimizer of the quadratic model
            decrement = float(-gradient@step)  # lambda^2 = g^T H^-1 g; lambda^2/2 ~ F - F*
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
        pure = method == "newton" and options["line_search"] == "none"
        alpha, candidate = _line_search(value, gradient_at, z, F, gradient, step, residual_at,
                                        alpha, options, interior_only=pure)
        if alpha is None:
            return z, iterations, True  # no further progress possible in floating point
        z = candidate
        iterations += 1
        if method == "newton":
            _log(log, problem, z, t, stage, decrement=decrement/2, step_length=alpha)
        else:
            _log(log, problem, z, t, stage, gradient_norm=float(np.sqrt(decrement)),
                 step_length=alpha)
    return z, iterations, converged


def barrier_hessian_condition(problem, z, t):
    """Condition number of the barrier Hessian t*2dt*I + G^T diag(1/s^2) G at z."""
    inverse = 1.0/(problem.h-problem.G@z)
    hessian = (problem.G.T*(inverse*inverse))@problem.G
    hessian[np.diag_indices_from(hessian)] += t*problem.scale
    eigenvalues = np.linalg.eigvalsh(hessian)
    return float(eigenvalues[-1]/eigenvalues[0])


def solve_barrier(problem, method="newton", **overrides):
    """Barrier method on one reduced problem. Returns (z, record)."""
    if method not in METHODS:
        raise ValueError(f"method must be one of {METHODS}")
    options = {**DEFAULTS, **overrides}
    if options["line_search"] not in LINE_SEARCHES:
        raise ValueError(f"line_search must be one of {LINE_SEARCHES}")
    started = time.perf_counter()
    z, slack = problem.phase_one()
    m = problem.rows
    t = options["t0"] if options["t0"] is not None else m/max(problem.objective(z), 1e-9)
    log = {"iteration": [], "objective": [], "t": [], "stage": []}
    total, stages, all_converged = 0, 0, True
    central_path = []
    while True:
        z, used, converged = _center(problem, z, t, method, options, log, stages)
        total += used
        all_converged &= converged
        stages += 1
        objective = problem.objective(z)
        # At the centred point lambda_i = 1/(t s_i) are dual feasible with duality gap m/t,
        # so J(z) - J* <= m/t: a guaranteed stopping bound.
        gap = m/t
        point = {"stage": stages, "t": t, "objective": objective, "gap_bound": gap,
                 "iterations": used, "converged": bool(converged)}
        if options["record_condition"]:
            point["hessian_condition"] = barrier_hessian_condition(problem, z, t)
        central_path.append(point)
        if gap <= options["gap_tolerance"]*max(1.0, objective) or stages >= options["max_stages"]:
            break
        t *= options["mu"]
    reached = gap <= options["gap_tolerance"]*max(1.0, objective)
    record = {"method": method, "status": "optimal" if reached and all_converged
              else "iteration_limit", "objective": objective, "duality_gap_bound": gap,
              "iterations": total, "outer_stages": stages, "variables": problem.variables,
              "constraints": m, "dropped_constant_rows": problem.dropped_constant_rows,
              "phase1_min_slack": slack, "all_centering_converged": bool(all_converged),
              "wall_time_s": time.perf_counter()-started, "trace": log,
              "central_path": central_path, "mu": options["mu"],
              "line_search": options["line_search"]}
    return z, record


def solve_barrier_kkt(problem, infeasible_start=False, **overrides):
    """Barrier method with equality-constrained Newton on the full accelerations a.

    Instead of eliminating E a = e (v_T = 0, p_T = goal) with a null-space basis, each
    centering step solves the KKT system of the equality-constrained Newton problem

        [ H   E^T ] [ da ]   [ -g ]        H = t 2dt I + G^T diag(1/s^2) G
        [ E    0  ] [ nu ] = [ -r ],       g = grad F_t(a),  r = E a - e.

    Feasible start (r = 0): a = a0 + N z0 from the same Phase I, and the iterates coincide
    with the reduced Newton method (da = N dz). Infeasible start: a point that satisfies the
    inequalities strictly but not E a = e; the line search then reduces the norm of the
    primal-dual residual (g + E^T nu, E a - e). Because the equalities are linear, a step
    of length alpha scales the equality residual by exactly (1 - alpha): the first accepted
    full step (alpha = 1) makes E a = e exact, and backtracked steps shrink it
    geometrically. Returns (a, record) with the same record fields as
    `solve_barrier` plus the equality residual per iteration.
    """
    options = {**DEFAULTS, **overrides}
    started = time.perf_counter()
    G, h, E, e, c = problem.G_full, problem.h_full, problem.E, problem.e, problem.scale
    z0, slack = problem.phase_one()
    a = problem.a0+problem.basis@z0
    if infeasible_start:
        direction = E.T@np.linalg.solve(E@E.T, np.ones(len(e)))
        size = 1.0/max(1e-12, float(np.linalg.norm(E@direction)))
        while size > 1e-12 and not np.all(h-G@(a+size*direction) > 0):
            size *= 0.5
        a = a+size*direction  # violates the endpoint equalities, keeps the interior
    nu = np.zeros(len(e))
    m = len(h)

    def objective(point):
        return float(problem.dt*(point@point))

    t = options["t0"] if options["t0"] is not None else m/max(objective(a), 1e-9)
    log = {"iteration": [], "objective": [], "t": [], "stage": [], "decrement": [],
           "equality_residual": []}
    total, stages, all_converged, central_path = 0, 0, True, []
    n = len(a)
    while True:
        used, converged = 0, False
        while used < options["max_newton_iterations"]:
            residual = h-G@a
            inverse = 1.0/residual
            gradient = t*c*a+G.T@inverse
            primal = E@a-e
            hessian = (G.T*(inverse*inverse))@G
            hessian[np.diag_indices_from(hessian)] += t*c
            kkt = np.block([[hessian, E.T], [E, np.zeros((len(e), len(e)))]])
            solution = np.linalg.solve(kkt, -np.r_[gradient, primal])
            step, nu_new = solution[:n], solution[n:]
            decrement = float(step@hessian@step)
            F = t*objective(a)-float(np.sum(np.log(residual)))
            feasible = float(np.linalg.norm(primal)) <= 1e-9*max(1.0, np.linalg.norm(e))
            if feasible and decrement/2 <= options["newton_tolerance"]*max(1.0, abs(F)):
                converged = True
                break
            alpha = 1.0
            if feasible:  # Armijo on F along a direction that keeps E a = e
                slope = float(gradient@step)
                while alpha >= 1e-16:
                    candidate = a+alpha*step
                    trial = h-G@candidate
                    if np.all(trial > 0) and (t*objective(candidate)-float(np.sum(np.log(trial)))
                                              <= F+0.25*alpha*slope+1e-13*abs(F)):
                        break
                    alpha *= 0.5
            else:  # backtrack on the primal-dual residual norm (infeasible-start Newton)
                norm = float(np.linalg.norm(np.r_[gradient+E.T@nu, primal]))
                delta_nu = nu_new-nu
                while alpha >= 1e-16:
                    candidate = a+alpha*step
                    trial = h-G@candidate
                    if np.all(trial > 0):
                        g_new = t*c*candidate+G.T@(1.0/trial)
                        new = float(np.linalg.norm(np.r_[g_new+E.T@(nu+alpha*delta_nu),
                                                         E@candidate-e]))
                        if new <= (1-0.25*alpha)*norm:
                            break
                    alpha *= 0.5
                nu = nu+alpha*delta_nu
            if alpha < 1e-16:
                converged = True
                break
            a = a+alpha*step
            used += 1
            log["iteration"].append(log["iteration"][-1]+1 if log["iteration"] else 1)
            log["objective"].append(objective(a))
            log["t"].append(t)
            log["stage"].append(stages)
            log["decrement"].append(decrement/2)
            log["equality_residual"].append(float(np.linalg.norm(E@a-e)))
        total += used
        all_converged &= converged
        stages += 1
        gap = m/t
        central_path.append({"stage": stages, "t": t, "objective": objective(a),
                             "gap_bound": gap, "iterations": used,
                             "converged": bool(converged)})
        if gap <= options["gap_tolerance"]*max(1.0, objective(a)) or stages >= options["max_stages"]:
            break
        t *= options["mu"]
    reached = gap <= options["gap_tolerance"]*max(1.0, objective(a))
    record = {"method": "newton-kkt", "infeasible_start": infeasible_start,
              "status": "optimal" if reached and all_converged else "iteration_limit",
              "objective": objective(a), "duality_gap_bound": gap, "iterations": total,
              "outer_stages": stages, "variables": n, "equality_constraints": len(e),
              "kkt_size": n+len(e), "constraints": m, "phase1_min_slack": slack,
              "all_centering_converged": bool(all_converged),
              "final_equality_residual": float(np.linalg.norm(E@a-e)),
              "wall_time_s": time.perf_counter()-started, "trace": log,
              "central_path": central_path, "mu": options["mu"]}
    return a, record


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


def solve_active_set(problem, max_iterations=5000, tolerance=1e-9):
    """Primal active-set method (OPT12) on the reduced QP min dt|z|^2 s.t. G z <= h.

    Start at the Phase I point (strictly feasible) with an empty working set W. Each
    iteration solves the equality-constrained QP on W through its KKT system. With the
    objective Hessian c I (c = 2 dt) that system reduces to

        (G_W G_W^T) lambda = -c G_W z,     d = -z - G_W^T lambda / c,

    solved by a Cholesky factorization (least squares if G_W has dependent rows):
    - d != 0: walk along d; the blocking-step ratio test (the "echo of the simplex ratio
      test") stops at the first fence, which joins W.
    - d == 0 and lambda >= 0: every KKT condition holds, so z is the global optimum.
    - d == 0 and some lambda_i < 0: release the most negative fence and continue.
    Returns (z, record) with the iteration count, adds/drops and final working-set size.
    """
    from scipy.linalg import LinAlgError, cho_factor, cho_solve

    started = time.perf_counter()
    G, h, c = problem.G, problem.h, problem.scale
    z, _ = problem.phase_one()
    working, adds, drops = [], 0, 0
    log = {"iteration": [], "objective": [], "working_set": []}
    status = "iteration_limit"
    for iteration in range(1, max_iterations+1):
        if working:
            A = G[working]
            gram = A@A.T
            rhs = -c*(A@z)
            try:
                lam = cho_solve(cho_factor(gram), rhs)
            except LinAlgError:
                lam = np.linalg.lstsq(gram, rhs, rcond=None)[0]
            d = -z-(A.T@lam)/c
        else:
            lam, d = np.zeros(0), -z
        if np.linalg.norm(d) <= tolerance*max(1.0, np.linalg.norm(z)):
            if not len(lam) or lam.min() >= -tolerance*c*max(1.0, np.linalg.norm(z)):
                status = "optimal"
                break
            drops += 1
            working.pop(int(np.argmin(lam)))
        else:
            slack = h-G@z
            rates = G@d
            blocking = np.flatnonzero(rates > 1e-14)
            blocking = blocking[~np.isin(blocking, working)]
            alpha, enter = 1.0, None
            if len(blocking):
                ratios = np.maximum(slack[blocking], 0.0)/rates[blocking]
                best = int(np.argmin(ratios))
                if ratios[best] < 1.0:
                    alpha, enter = float(ratios[best]), int(blocking[best])
            z = z+alpha*d
            if enter is not None:
                working.append(enter)
                adds += 1
        log["iteration"].append(iteration)
        log["objective"].append(problem.objective(z))
        log["working_set"].append(len(working))
    multipliers = np.zeros(len(h))
    if working and status == "optimal":
        multipliers[working] = lam
    record = {"method": "active_set", "status": status, "objective": problem.objective(z),
              "iterations": len(log["iteration"]), "adds": adds, "drops": drops,
              "working_set_size": len(working), "variables": problem.variables,
              "constraints": problem.rows,
              "max_violation": float(max(0.0, (G@z-h).max())),
              "wall_time_s": time.perf_counter()-started, "trace": log,
              "multipliers_nonzero": int(np.sum(multipliers > 1e-12))}
    return z, record
