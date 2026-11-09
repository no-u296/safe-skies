"""Script to run the course-method comparison between OSQP (solvers.py) and the custom Log-Barrier Gradient Descent solver (descent.py)."""

import time
from safe_skies.solvers import solve_independent
from safe_skies.descent import solve_easy_barrier


def main():
    print("==========================================================")
    print("   Safe Skies: Easy Problem Solver Method Comparison    ")
    print("==========================================================")
    
    #Load scenario instance
    try:
        instance = load_default_instance()
    except Exception:
        print("Default instance loading skipped; update import to match target scenario.")
        return

    #Benchmark  OSQP 
    t0 = time.time()
    sol_osqp = solve_independent_qp(instance)
    t_osqp = time.time() - t0
    print(f"\n[OSQP / Clarabel Solver]")
    print(f"  • Objective (J) : {sol_osqp.J:.4f} m²/s³")
    print(f"  • Solve Time    : {t_osqp:.4f} s")
    
    #Benchmark descent.py
    t0 = time.time()
    sol_gd = solve_easy_barrier_gd(instance)
    t_gd = time.time() - t0
    print(f"\n[Custom Barrier + Gradient Descent]")
    print(f"  • Objective (J) : {sol_gd.J:.4f} m²/s³")
    print(f"  • Iterations    : {sol_gd.history['iterations']}")
    print(f"  • Solve Time    : {t_gd:.4f} s")
    
    print("\nComparison complete.!")


if __name__ == "__main__":
    main()
