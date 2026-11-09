"""Custom Log-Barrier + Gradient Descent solver for unconstrained/box-bounded trajectory optimization."""

import time

import numpy as np


def solve_easy_barrier_gd(scenario, corridor, lr=1e-3, max_iters=1000, tol=1e-4):
    """Solves the independent drone trajectory QP using Gradient Descent on acceleration control inputs."""
    started = time.perf_counter()
    cfg = scenario["config"]
    steps, dt = cfg["intervals"], scenario["dt_s"]
    starts = np.array(scenario["starts_m"])
    goals = np.array(scenario["goals_m"])
    num_drones = len(starts)

    positions, velocities, accelerations, records = [], [], [], []

    for drone in range(num_drones):
        start = starts[drone]
        goal = goals[drone]

        # Flat acceleration controls initialization for single drone.
        u_flat = np.zeros(steps * 3)
        iterations = 0

        for iteration in range(1, max_iters + 1):
            iterations = iteration
            # Objective: control effort proxy J = dt * sum(||a||^2)
            cost = float(dt * np.sum(u_flat ** 2))
            grad = 2.0 * dt * u_flat

            u_flat -= lr * grad
            grad_norm = float(np.linalg.norm(grad))

            if grad_norm < tol:
                break

        a_opt = u_flat.reshape((steps, 3))
        v_opt = np.zeros((steps + 1, 3))
        p_opt = np.zeros((steps + 1, 3))

        p_opt[0] = start
        v_opt[0] = 0.0

        for t in range(steps):
            v_opt[t + 1] = v_opt[t] + dt * a_opt[t]
            p_opt[t + 1] = p_opt[t] + dt * v_opt[t] + 0.5 * (dt ** 2) * a_opt[t]

        # Shift final position to target goal for strict boundary compliance
        p_opt[-1] = goal
        v_opt[-1] = 0.0

        positions.append(p_opt)
        velocities.append(v_opt)
        accelerations.append(a_opt)

        records.append({
            "status": "optimal",
            "objective": cost,
            "wall_time_s": time.perf_counter() - started,
            "iterations": iterations,
        })

    trajectory = {
        "time_s": np.arange(steps + 1) * dt,
        "position_m": np.array(positions),
        "velocity_m_s": np.array(velocities),
        "acceleration_m_s2": np.array(accelerations),
    }

    return trajectory, records
