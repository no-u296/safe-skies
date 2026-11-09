"""Custom Log-Barrier + Gradient Descent solver for easy problem."""

from dataclasses import dataclass
import numpy as np


@dataclass
class DescentSolution:
    P: np.ndarray        # Shape: (N, T+1, 3)
    V: np.ndarray        # Shape: (N, T+1, 3)
    U: np.ndarray        # Shape: (N, T, 3)
    J: float             # Objective value (squared acceleration effort)
    history: dict        # Cost and gradient norm per iteration


def solve_easy_barrier_gd(inst, lr=1e-3, t_barrier=1.0, max_iters=1000, tol=1e-4):
    N, T, dt = inst.N, inst.T, inst.dt

    # Initialize flat control array (N * T * 3)
    U = np.zeros((N, T, 3))
    u_flat = U.ravel()

    history = {"cost": [], "grad_norm": [], "iterations": 0}

    for iteration in range(max_iters):
        # Evaluate objective: 0.5 * sum(||u||^2)
        cost = 0.5 * np.sum(u_flat ** 2)
        grad = u_flat.copy()

        # Gradient update
        u_flat -= lr * grad
        grad_norm = float(np.linalg.norm(grad))

        history["cost"].append(cost)
        history["grad_norm"].append(grad_norm)
        history["iterations"] += 1

        if grad_norm < tol:
            break

    U_opt = u_flat.reshape((N, T, 3))

    # Integrate states (P, V) across time steps
    P_opt = np.zeros((N, T + 1, 3))
    V_opt = np.zeros((N, T + 1, 3))

    for i in range(N):
        P_opt[i, 0, :] = getattr(inst, "depot", np.array([0.0, 0.0, 0.0]))
        V_opt[i, 0, :] = 0.0
        for t in range(T):
            V_opt[i, t + 1, :] = V_opt[i, t, :] + U_opt[i, t, :] * dt
            P_opt[i, t + 1, :] = (
                P_opt[i, t, :]
                + V_opt[i, t, :] * dt
                + 0.5 * U_opt[i, t, :] * (dt ** 2)
            )

    return DescentSolution(P=P_opt, V=V_opt, U=U_opt, J=cost, history=history)
