"""KKT optimality certificate for the easy QP (OPT12: certify the landing point)."""

import copy

import numpy as np

from safe_skies.descent import solve_easy_barrier
from safe_skies.solvers import solve_independent
from safe_skies.verification import kkt_certificate


def limited_case():
    """100 m flight with active acceleration, speed and altitude-band limits."""
    scenario = {"starts_m": [[0.0, 0.0, 30.0]], "goals_m": [[100.0, 5.0, 31.0]], "dt_s": 1.0,
                "config": {"intervals": 60, "solver": "CLARABEL",
                           "velocity_component_limit_m_s": 2.0,
                           "acceleration_component_limit_m_s2": 0.5,
                           "building_vertical_margin_m": 5.0, "separation_m": 1.0,
                           "verification_tolerance": 1e-5}}
    corridor = {"lower_m": [-50.0, -10.0, 29.0], "upper_m": [150.0, 10.0, 32.0]}
    return scenario, corridor


def test_solver_and_newton_optima_are_certified_with_matching_multipliers():
    scenario, corridor = limited_case()
    qp, _ = solve_independent(scenario, corridor)
    newton, _ = solve_easy_barrier(scenario, corridor, "newton")
    a = kkt_certificate(scenario, corridor, qp, 0)
    b = kkt_certificate(scenario, corridor, newton, 0)
    assert a["certified"] and b["certified"]
    assert a["binding_rows"] > 0  # the limits really are active
    assert a["active_rows"] == b["active_rows"]
    assert abs(a["objective"]-b["objective"]) <= 1e-6*a["objective"]


def test_budget_limited_gradient_descent_fails_stationarity():
    scenario, corridor = limited_case()
    trajectory, records = solve_easy_barrier(scenario, corridor, "gradient",
                                             max_gradient_iterations=200)
    assert records[0]["status"] == "iteration_limit"
    report = kkt_certificate(scenario, corridor, trajectory, 0)
    assert not report["certified"] and report["stationarity_relative"] > 1e-3
    assert report["primal_violation"] == 0  # still feasible: it is the optimality that fails


def test_perturbed_optimum_fails_and_infeasible_point_reports_violation():
    scenario, corridor = limited_case()
    qp, _ = solve_independent(scenario, corridor)
    # Move along the null space so endpoints stay exact but optimality is lost.
    from safe_skies.descent import ReducedProblem

    problem = ReducedProblem(scenario, corridor, 0)
    a = qp["acceleration_m_s2"][0].reshape(-1)
    z = problem.basis.T@(a-problem.a0)
    for scale, check in ((0.98, "stationarity"), (1.05, "primal")):
        moved = copy.deepcopy(qp)
        moved["acceleration_m_s2"] = (problem.a0+problem.basis@(scale*z)).reshape(1, -1, 3)
        report = kkt_certificate(scenario, corridor, moved, 0)
        assert not report["certified"]
        if check == "primal":
            assert report["primal_violation"] > 1e-6
        else:
            assert report["stationarity_relative"] > 1e-4


def test_unconstrained_optimum_has_no_active_rows():
    scenario, corridor = limited_case()
    scenario = copy.deepcopy(scenario)
    scenario["config"].update(velocity_component_limit_m_s=100.0,
                              acceleration_component_limit_m_s2=100.0)
    corridor = {"lower_m": [-500.0, -500.0, 0.0], "upper_m": [600.0, 500.0, 100.0]}
    qp, _ = solve_independent(scenario, corridor)
    report = kkt_certificate(scenario, corridor, qp, 0)
    assert report["certified"] and report["active_rows"] == 0
    assert np.isclose(report["complementarity_gap"], 0.0)
