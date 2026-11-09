"""Script to run course-method comparison between OSQP/Clarabel (solvers.py) and custom Log-Barrier GD (descent.py)."""

import time

from safe_skies.descent import solve_easy_barrier_gd
from safe_skies.solvers import solve_independent


def build_default_scenario():
    """Builds a standard test scenario and corridor for benchmarking."""
    scenario = {
        "starts_m": [[0.0, 0.0, 30.0]],
        "goals_m": [[10.0, 0.0, 30.0]],
        "dt_s": 1.0,
        "config": {
            "intervals": 10,
            "solver": "CLARABEL",
            "velocity_component_limit_m_s": 100.0,
            "acceleration_component_limit_m_s2": 100.0,
            "building_vertical_margin_m": 5.0,
            "separation_m": 1.0,
            "verification_tolerance": 1e-5,
        },
    }
    corridor = {"lower_m": [-100.0, -100.0, 25.0], "upper_m": [100.0, 100.0, 60.0]}
    return scenario, corridor


def main():
    print("==========================================================")
    print("   Safe Skies: Easy Problem Solver Method Comparison    ")
    print("==========================================================")

    scenario, corridor = build_default_scenario()

    # Benchmark solvers.py
    t0 = time.perf_counter()
    traj_qp, rec_qp = solve_independent(scenario, corridor)
    t_qp = time.perf_counter() - t0

    obj_qp = rec_qp[0]["objective"] if rec_qp and rec_qp[0]["objective"] is not None else 0.0
    print("\n[QP Reference Solver (solvers.py)]")
    print(f"  • Objective (J) : {obj_qp:.4f}")
    print(f"  • Solve Time    : {t_qp:.4f} s")

    # Benchmark descent.py
    t0 = time.perf_counter()
    traj_gd, rec_gd = solve_easy_barrier_gd(scenario, corridor)
    t_gd = time.perf_counter() - t0

    obj_gd = rec_gd[0]["objective"] if rec_gd and rec_gd[0]["objective"] is not None else 0.0
    iters_gd = rec_gd[0]["iterations"] if rec_gd else 0

    print("\n[Custom Barrier + Gradient Descent (descent.py)]")
    print(f"  • Objective (J) : {obj_gd:.4f}")
    print(f"  • Iterations    : {iters_gd}")
    print(f"  • Solve Time    : {t_gd:.4f} s")

    print("\nComparison complete!")


if __name__ == "__main__":
    main()
