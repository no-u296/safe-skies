"""Solver-independent continuous-time certificates for saved trajectories."""

import numpy as np


def closest_approach(r, v, a, dt):
    """Exact minimum of ||r + t*v + t²*a/2|| over one interval."""
    # The squared distance is a quartic in t; its minimum is at an endpoint or where the
    # derivative vanishes. Half the derivative is this cubic (highest power first):
    # (a.a/2) t^3 + (3/2 v.a) t^2 + (v.v + r.a) t + r.v.
    coefficients = [np.dot(a, a)/2, 1.5*np.dot(v, a),
                    np.dot(v, v)+np.dot(r, a), np.dot(r, v)]
    roots = np.roots(np.trim_zeros(coefficients, "f"))
    times = [0.0, dt]+[float(t.real) for t in roots
                           if abs(t.imag) < 1e-8 and 0 < t.real < dt]
    distances = [np.linalg.norm(r+t*v+0.5*t*t*a) for t in times]
    index = int(np.argmin(distances))
    return float(distances[index]), times[index]


def pairwise_separation(p, v, a, dt):
    """Exact continuous minimum distance per drone pair, plus the knot-only minimum.

    Relative motion is quadratic per interval, so squared distance is quartic and its
    minima come from interval endpoints and real roots of the cubic derivative.
    Returns one dict per pair; SCP can use `time_s` to add constraints at violations.
    """
    n, steps = p.shape[0], a.shape[1]
    pairs = []
    for i in range(n):
        for j in range(i+1, n):
            best = (float("inf"), 0.0)
            for k in range(steps):
                distance, time = closest_approach(p[i, k]-p[j, k], v[i, k]-v[j, k],
                                                 a[i, k]-a[j, k], dt)
                if distance < best[0]:
                    best = distance, k*dt+time
            pairs.append({"drones": [i, j], "minimum_distance_m": best[0],
                          "time_s": best[1], "knot_minimum_m": float(
                              np.min(np.linalg.norm(p[i]-p[j], axis=1)))})
    return pairs


def verify(scenario, corridor, buildings, trajectory):
    cfg, dt = scenario["config"], scenario["dt_s"]
    n, steps = len(scenario["starts_m"]), cfg["intervals"]
    shapes = {"position_m": (n, steps+1, 3), "velocity_m_s": (n, steps+1, 3),
              "acceleration_m_s2": (n, steps, 3), "time_s": (steps+1,)}
    if any(np.shape(trajectory[k]) != s or not np.isfinite(trajectory[k]).all()
           for k, s in shapes.items()):
        return {"independent_feasible": False, "joint_feasible": False,
                "error": "Invalid trajectory shape or nonfinite values"}
    p, v, a = (trajectory[k] for k in ("position_m", "velocity_m_s", "acceleration_m_s2"))
    controls = np.concatenate((p, p[:, :-1]+0.5*dt*v[:, :-1]), axis=1)
    cell_chain = corridor.get("kind") == "fixed_convex_cell_chains"
    if cell_chain:
        from shapely.geometry import shape

        from safe_skies.planning import certify_cell, inflated_obstacles
        corridor_error, unsafe_cells = 0.0, 0
        obstacles = inflated_obstacles(buildings, cfg)
        domain = shape(corridor["map_domain"])
        for i, cells in enumerate(corridor["drone_cells"]):
            for k, cell_id in enumerate(corridor["interval_cell_ids"][i]):
                cell = cells[cell_id]
                bezier = np.array([p[i, k], p[i, k]+0.5*dt*v[i, k], p[i, k+1]])
                corridor_error = max(corridor_error, np.max(
                    bezier@np.array(cell["A"]).T-np.array(cell["b"])))
            unsafe_cells += sum(not certify_cell(c, obstacles, domain,
                                                cfg["building_vertical_margin_m"])
                                for c in cells)
        clearance_error = float(unsafe_cells)
        certificate = "Bezier arc in assigned convex prism; every prism rechecked against modeled obstacles"
    else:
        lower, upper = np.array(corridor["lower_m"]), np.array(corridor["upper_m"])
        roof = max(f["properties"]["modeled_height_m"] for f in buildings["features"])
        corridor_error = max(np.max(lower-controls), np.max(controls-upper))
        clearance_error = roof+cfg["building_vertical_margin_m"]-np.min(controls[:, :, 2])
        certificate = "Bezier altitude above every modeled roof plus vertical margin"
    errors = {
        "time_grid_s": np.max(np.abs(trajectory["time_s"]-np.arange(steps+1)*dt)),
        "position_dynamics_m": np.max(np.abs(p[:, 1:]-p[:, :-1]-dt*v[:, :-1]-0.5*dt**2*a)),
        "velocity_dynamics_m_s": np.max(np.abs(v[:, 1:]-v[:, :-1]-dt*a)),
        "start_position_m": np.max(np.abs(p[:, 0]-scenario["starts_m"])),
        "end_position_m": np.max(np.abs(p[:, -1]-scenario["goals_m"])),
        "boundary_velocity_m_s": np.max(np.abs(v[:, [0, -1]])),
        "velocity_component_m_s": np.max(np.abs(v))-cfg["velocity_component_limit_m_s"],
        "acceleration_component_m_s2": np.max(np.abs(a))-cfg["acceleration_component_limit_m_s2"],
        "corridor_m": corridor_error,
        "building_certificate_failure": clearance_error,
    }
    # Velocity is affine on each interval, so its component extrema occur at knots.
    pairs = pairwise_separation(p, v, a, dt)
    tol = cfg["verification_tolerance"]
    independent = all(value <= tol for value in errors.values())
    separation_ok = all(pair["minimum_distance_m"] >= cfg["separation_m"]-tol for pair in pairs)
    return {"schema_version": 1, "independent_feasible": independent,
            "joint_feasible": independent and separation_ok, "separation_satisfied": separation_ok,
            "tolerance": tol, "violations": {k: float(max(0, v)) for k, v in errors.items()},
            "pairwise_minima": pairs, "objective_recomputed": float(dt*np.sum(a*a)),
            "building_certificate": certificate,
            "scope": "Feasibility under scenario height assumptions; no observed height guarantee"}


def kkt_certificate(scenario, corridor, trajectory, drone, active_tolerance=1e-3,
                    stationarity_tolerance=1e-4, feasibility_tolerance=1e-6,
                    gap_tolerance=1e-5):
    """Solver-independent KKT certificate for one drone's easy-problem QP.

    The QP is rewritten exactly as `descent.ReducedProblem`: min dt(|a0|^2 + |z|^2) subject
    to G z <= h, with a = a0 + N z (dynamics and endpoint equalities eliminated). For a
    convex QP the four KKT conditions are sufficient for global optimality:

    1. primal feasibility   G z <= h  (and the trajectory satisfies a = a0 + N z)
    2. dual feasibility     lambda >= 0
    3. complementarity      lambda_i (h - G z)_i = 0
    4. stationarity         grad J(z) + G^T lambda = 0,  grad J(z) = 2 dt z

    Multipliers are recovered on near-active rows (slack <= active_tolerance) by
    nonnegative least squares, so condition 2 holds by construction and lambda = 0 on the
    other rows. Interior-point solutions satisfy condition 3 only approximately (each active
    row keeps a slack of about 1/(t lambda)), so complementarity is measured as the duality
    gap lambda^T (h - G z): with exact stationarity, J(z) - J* <= lambda^T (h - G z).
    The numerical certificate checks stationarity, primal feasibility and complementarity
    against tolerances. With nonzero stationarity residual, complementarity alone is not a
    rigorous suboptimality bound. A gradient-descent iterate far from the optimum fails on
    stationarity; solver and barrier-Newton optima pass. Use verify() separately to validate
    the saved position and velocity arrays; this function checks reduced accelerations.
    """
    from scipy.optimize import nnls

    from safe_skies.descent import ReducedProblem

    problem = ReducedProblem(scenario, corridor, drone)
    a = np.asarray(trajectory["acceleration_m_s2"][drone], float).reshape(-1)
    # Back to reduced coordinates (a = a0 + N z, N orthonormal, a0 orthogonal to N).
    z = problem.basis.T@(a-problem.a0)
    equality_residual = float(np.linalg.norm(a-(problem.a0+problem.basis@z)))
    slack = problem.h-problem.G@z
    active = np.flatnonzero(slack <= active_tolerance)
    gradient = problem.scale*z  # grad of dt |z|^2
    # Stationarity asks for lambda >= 0 with grad + G_A^T lambda = 0: a nonnegative least
    # squares problem. Its residual is how far the point is from satisfying KKT.
    if len(active):
        multipliers, _ = nnls(problem.G[active].T, -gradient, maxiter=50*len(active))
    else:
        multipliers = np.zeros(0)
    residual = gradient+problem.G[active].T@multipliers
    scale = max(1.0, float(np.linalg.norm(gradient)))
    stationarity = float(np.linalg.norm(residual))/scale
    primal = float(max(0.0, -slack.min()))
    complementarity = float(np.max(np.abs(multipliers*slack[active]))) if len(active) else 0.0
    binding = multipliers > 1e-9
    report = {
        "drone": drone, "variables": problem.variables, "constraints": problem.rows,
        "active_rows": int(len(active)), "binding_rows": int(binding.sum()),
        "stationarity_relative": stationarity, "primal_violation": primal,
        "equality_residual": equality_residual, "dual_min": float(multipliers.min())
        if len(active) else 0.0, "complementarity_max": complementarity,
        "complementarity_gap": float(multipliers@slack[active]) if len(active) else 0.0,
        "objective": problem.objective(z),
    }
    report["relative_gap_bound"] = report["complementarity_gap"]/max(1.0, report["objective"])
    report["certified"] = bool(stationarity <= stationarity_tolerance
                               and primal <= feasibility_tolerance
                               and equality_residual <= 1e-6*max(1.0, np.linalg.norm(a))
                               and report["relative_gap_bound"] <= gap_tolerance)
    return report
