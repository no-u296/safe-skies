"""Convex single-drone QPs with exact constant-acceleration dynamics.

`build_drone_qp` is shared by the independent solves here and by any coordinated
(SCP) solve, which adds pairwise separation constraints to the same per-drone model.
"""

import time

import cvxpy as cp
import numpy as np


def build_drone_qp(scenario, corridor, drone):
    """Variables and constraints for one drone: dynamics, boundaries, limits, corridor.

    Returns (p, v, a, constraints). The objective is `control_effort(a, dt)`.
    """
    cfg = scenario["config"]
    steps, dt = cfg["intervals"], scenario["dt_s"]
    start, goal = scenario["starts_m"][drone], scenario["goals_m"][drone]
    # States at the steps+1 knots; one constant acceleration per interval (the control).
    p, v, a = cp.Variable((steps+1, 3)), cp.Variable((steps+1, 3)), cp.Variable((steps, 3))
    constraints = [p[0] == start, p[-1] == goal, v[0] == 0, v[-1] == 0,  # rest to rest
                   # Exact double integrator for piecewise-constant acceleration (linear).
                   p[1:] == p[:-1]+dt*v[:-1]+0.5*dt**2*a,
                   v[1:] == v[:-1]+dt*a,
                   # Per-axis (infinity-norm) limits keep this a QP; a 2-norm would be an SOCP.
                   cp.abs(v) <= cfg["velocity_component_limit_m_s"],
                   cp.abs(a) <= cfg["acceleration_component_limit_m_s2"]]
    # Bezier controls certify the entire quadratic arc, not just its knots: on an interval
    # the path is a quadratic Bezier curve with controls p_k, p_k + dt v_k / 2, p_{k+1}; it
    # lies in their convex hull, so all three inside the convex cell => the whole arc is.
    if corridor.get("kind") == "fixed_convex_cell_chains":
        ids = np.array(corridor["interval_cell_ids"][drone])
        for index, cell in enumerate(corridor["drone_cells"][drone]):
            knots = np.flatnonzero(ids == index)
            matrix, rhs = np.array(cell["A"]), np.array(cell["b"])  # cell = {x : A x <= b}
            for controls in (p[knots], p[knots+1], p[knots]+0.5*dt*v[knots]):
                constraints.append(controls@matrix.T <= rhs)
    else:
        for controls in (p, p[:-1]+0.5*dt*v[:-1]):
            constraints += [controls >= corridor["lower_m"], controls <= corridor["upper_m"]]
    return p, v, a, constraints


def control_effort(a, dt):
    """Control-effort proxy J = dt * sum ||a||^2 (not battery energy)."""
    return dt*cp.sum_squares(a)


def solve_independent(scenario, corridor):
    cfg = scenario["config"]
    steps, dt = cfg["intervals"], scenario["dt_s"]
    positions, velocities, accelerations, records = [], [], [], []
    for drone in range(len(scenario["starts_m"])):
        p, v, a, constraints = build_drone_qp(scenario, corridor, drone)
        problem = cp.Problem(cp.Minimize(control_effort(a, dt)), constraints)
        started = time.perf_counter()
        try:
            problem.solve(solver=cfg["solver"], canon_backend=cp.SCIPY_CANON_BACKEND)
        except cp.error.SolverError as error:
            records.append({"status": "solver_error", "objective": None,
                            "wall_time_s": time.perf_counter()-started, "error": str(error)})
            return None, records
        objective = (float(problem.value) if problem.value is not None
                     and np.isfinite(problem.value) else None)
        records.append({"status": problem.status, "objective": objective,
                        "wall_time_s": time.perf_counter()-started,
                        "iterations": problem.solver_stats.num_iters})
        if problem.status not in (cp.OPTIMAL, cp.OPTIMAL_INACCURATE):
            return None, records
        positions.append(p.value)
        velocities.append(v.value)
        accelerations.append(a.value)
    return {"time_s": np.arange(steps+1)*dt, "position_m": np.array(positions),
            "velocity_m_s": np.array(velocities),
            "acceleration_m_s2": np.array(accelerations)}, records
