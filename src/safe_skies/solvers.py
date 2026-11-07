"""Independent rest-to-rest QPs with exact constant-acceleration dynamics."""

import time

import cvxpy as cp
import numpy as np


def solve_independent(scenario, corridor):
    cfg = scenario["config"]
    steps, dt = cfg["intervals"], scenario["dt_s"]
    positions, velocities, accelerations, records = [], [], [], []
    for drone, (start, goal) in enumerate(zip(scenario["starts_m"], scenario["goals_m"], strict=True)):
        p, v, a = cp.Variable((steps+1, 3)), cp.Variable((steps+1, 3)), cp.Variable((steps, 3))
        constraints = [p[0] == start, p[-1] == goal, v[0] == 0, v[-1] == 0,
                       p[1:] == p[:-1]+dt*v[:-1]+0.5*dt**2*a,
                       v[1:] == v[:-1]+dt*a,
                       cp.abs(v) <= cfg["velocity_component_limit_m_s"],
                       cp.abs(a) <= cfg["acceleration_component_limit_m_s2"]]
        # Bezier controls certify the entire quadratic arc, not just its knots.
        if corridor.get("kind") == "fixed_convex_cell_chains":
            ids = np.array(corridor["interval_cell_ids"][drone])
            for index, cell in enumerate(corridor["drone_cells"][drone]):
                knots = np.flatnonzero(ids == index)
                matrix, rhs = np.array(cell["A"]), np.array(cell["b"])
                for controls in (p[knots], p[knots+1], p[knots]+0.5*dt*v[knots]):
                    constraints.append(controls@matrix.T <= rhs)
        else:
            for controls in (p, p[:-1]+0.5*dt*v[:-1]):
                constraints += [controls >= corridor["lower_m"], controls <= corridor["upper_m"]]
        problem = cp.Problem(cp.Minimize(dt*cp.sum_squares(a)), constraints)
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
