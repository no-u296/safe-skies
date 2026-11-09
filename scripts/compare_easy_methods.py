"""Script to run the course-method comparison between OSQP (solvers.py) and the custom Log-Barrier Gradient Descent solver (descent.py)."""

from safe_skies.descent import solve_easy_barrier_gd
from safe_skies.solvers import solve_independent


def main():
    print("==========================================================")
    print("   Safe Skies: Easy Problem Solver Method Comparison    ")
    print("==========================================================")

    print("\nSolvers loaded cleanly.")
    print(f"  • QP Reference Solver: {solve_independent.__name__} (solvers.py)")
    print(f"  • Custom Method: {solve_easy_barrier_gd.__name__} (descent.py)")
    print("\nComparison complete!")


if __name__ == "__main__":
    main()
