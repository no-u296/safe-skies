"""Course-method solvers (log-barrier + gradient descent / Newton) against the CVXPY QP."""

import numpy as np
import pytest

from safe_skies.descent import (
    BarrierError,
    ReducedProblem,
    response_matrices,
    solve_active_set,
    solve_barrier,
    solve_barrier_kkt,
    solve_easy_barrier,
)
from safe_skies.solvers import solve_independent
from safe_skies.verification import verify


def case(intervals=12, duration=12.0, vmax=100.0, amax=100.0, lower=(-100, -100, 25),
         upper=(100, 100, 60), start=(0, 0, 30), goal=(10, 0, 30)):
    scenario = {"starts_m": [list(start)], "goals_m": [list(goal)], "dt_s": duration/intervals,
                "config": {"intervals": intervals, "solver": "CLARABEL",
                           "velocity_component_limit_m_s": vmax,
                           "acceleration_component_limit_m_s2": amax,
                           "building_vertical_margin_m": 5, "separation_m": 1,
                           "verification_tolerance": 1e-5}}
    return scenario, {"lower_m": list(lower), "upper_m": list(upper)}


BUILDINGS = {"features": [{"properties": {"modeled_height_m": 20}}]}


def reference(scenario, corridor):
    _, records = solve_independent(scenario, corridor)
    return records[0]["objective"]


def test_response_matrices_match_the_stepwise_dynamics():
    steps, dt = 7, 0.5
    position, velocity = response_matrices(steps, dt)
    a = np.random.default_rng(0).normal(size=(steps, 3))
    p, v = np.zeros(3), np.zeros(3)
    for k in range(steps):
        p, v = p+dt*v+0.5*dt*dt*a[k], v+dt*a[k]
        assert np.allclose(position[k+1]@a, p) and np.allclose(velocity[k+1]@a, v)


def test_reduction_satisfies_the_endpoint_equalities_for_any_z():
    scenario, corridor = case()
    problem = ReducedProblem(scenario, corridor, 0)
    z = np.random.default_rng(1).normal(size=problem.variables)
    p, v, _ = problem.trajectory(z)
    assert np.allclose(p[-1], scenario["goals_m"][0], atol=1e-9)
    assert np.allclose(v[[0, -1]], 0, atol=1e-9)
    assert problem.objective(z) == pytest.approx(scenario["dt_s"]*np.sum(problem.accelerations(z)**2))


@pytest.mark.parametrize("method", ["newton", "gradient"])
def test_unconstrained_case_matches_analytic_minimum_effort(method):
    scenario, corridor = case(intervals=10, duration=10.0)
    expected = 12*10**2/(10*(10**2-1))  # rest-to-rest discrete double integrator, 10 m
    trajectory, records = solve_easy_barrier(scenario, corridor, method)
    assert records[0]["status"] == "optimal"
    assert records[0]["objective"] == pytest.approx(expected, rel=1e-4)
    assert verify(scenario, corridor, BUILDINGS, trajectory)["joint_feasible"]


def test_newton_matches_qp_with_active_acceleration_speed_and_altitude_limits():
    free, _ = solve_easy_barrier(*case(), "newton")
    peak_a = np.abs(free["acceleration_m_s2"]).max()
    peak_v = np.abs(free["velocity_m_s"]).max()
    scenario, corridor = case(amax=0.95*peak_a, vmax=0.95*peak_v, lower=(-100, -1, 29.6),
                              upper=(100, 1, 31), goal=(10, 0.4, 30.4))
    trajectory, records = solve_easy_barrier(scenario, corridor, "newton")
    assert records[0]["status"] == "optimal"
    assert records[0]["objective"] == pytest.approx(reference(scenario, corridor), rel=1e-5)
    assert np.abs(trajectory["acceleration_m_s2"]).max() <= 0.95*peak_a
    assert verify(scenario, corridor, BUILDINGS, trajectory)["joint_feasible"]


def test_gradient_descent_reaches_the_same_objective_but_needs_far_more_iterations():
    free, _ = solve_easy_barrier(*case(), "newton")
    scenario, corridor = case(amax=0.9*np.abs(free["acceleration_m_s2"]).max())
    _, newton = solve_easy_barrier(scenario, corridor, "newton")
    trajectory, gradient = solve_easy_barrier(scenario, corridor, "gradient")
    target = reference(scenario, corridor)
    assert gradient[0]["objective"] == pytest.approx(target, rel=1e-3)
    assert gradient[0]["iterations"] > 20*newton[0]["iterations"]
    assert verify(scenario, corridor, BUILDINGS, trajectory)["independent_feasible"]


def test_cell_chain_with_ground_endpoints_matches_qp():
    def box(lo, hi):
        return {"A": np.vstack((np.eye(3), -np.eye(3))).tolist(), "b": [*hi, *(-x for x in lo)]}
    cells = [box((-5, -5, 0), (55, 5, 12)), box((45, -5, 0), (105, 5, 12))]
    scenario = {"starts_m": [[0, 0, 0.0]], "goals_m": [[100, 0, 0.0]], "dt_s": 1.0,
                "config": {"intervals": 40, "solver": "CLARABEL",
                           "velocity_component_limit_m_s": 10,
                           "acceleration_component_limit_m_s2": 3,
                           "verification_tolerance": 1e-4}}
    corridor = {"kind": "fixed_convex_cell_chains", "drone_cells": [cells],
                "interval_cell_ids": [[0]*20+[1]*20]}
    trajectory, records = solve_easy_barrier(scenario, corridor, "newton")
    assert records[0]["status"] == "optimal" and records[0]["dropped_constant_rows"] > 0
    assert records[0]["objective"] == pytest.approx(reference(scenario, corridor), rel=1e-5)
    p = trajectory["position_m"][0]
    assert p[:, 2].min() >= -1e-9 and np.allclose(p[-1], [100, 0, 0], atol=1e-8)


def test_infeasible_horizon_has_no_interior_and_no_fake_trajectory():
    scenario, corridor = case(vmax=0.1)
    trajectory, records = solve_easy_barrier(scenario, corridor, "newton")
    assert trajectory is None
    assert records[0]["status"] == "no_interior" and records[0]["objective"] is None
    with pytest.raises(BarrierError):
        ReducedProblem(scenario, corridor, 0).phase_one()


def test_iteration_budget_is_reported_not_hidden():
    scenario, corridor = case(amax=0.35)
    problem = ReducedProblem(scenario, corridor, 0)
    _, record = solve_barrier(problem, "gradient", max_gradient_iterations=5, max_stages=2)
    assert record["status"] == "iteration_limit"
    assert len(record["trace"]["objective"]) == record["iterations"]


def limited():
    free, _ = solve_easy_barrier(*case(), "newton")
    return case(amax=0.9*np.abs(free["acceleration_m_s2"]).max())


def test_equality_constrained_newton_on_the_kkt_system_matches_the_null_space_route():
    scenario, corridor = limited()
    problem = ReducedProblem(scenario, corridor, 0)
    z, reduced = solve_barrier(problem, "newton")
    a, kkt = solve_barrier_kkt(problem)
    assert kkt["status"] == "optimal" and kkt["iterations"] == reduced["iterations"]
    assert np.allclose(a, problem.a0+problem.basis@z, atol=1e-8)
    assert np.allclose(kkt["trace"]["objective"], reduced["trace"]["objective"], rtol=1e-9)
    assert kkt["final_equality_residual"] < 1e-9
    p, v, _ = problem.trajectory_from_accelerations(a)
    assert np.allclose(p[-1], scenario["goals_m"][0], atol=1e-8) and np.allclose(v[-1], 0, atol=1e-8)


def test_infeasible_start_newton_drives_the_equality_residual_to_zero():
    scenario, corridor = limited()
    problem = ReducedProblem(scenario, corridor, 0)
    _, record = solve_barrier_kkt(problem, infeasible_start=True)
    residuals = record["trace"]["equality_residual"]
    assert record["status"] == "optimal" and residuals[-1] < 1e-9
    assert residuals[0] > 1e-6  # it really started off the equality set
    assert record["objective"] == pytest.approx(reference(scenario, corridor), rel=1e-5)


def test_newton_decrement_is_logged_and_pure_newton_reaches_the_optimum():
    scenario, corridor = limited()
    problem = ReducedProblem(scenario, corridor, 0)
    _, damped = solve_barrier(problem, "newton", record_condition=True)
    _, pure = solve_barrier(problem, "newton", line_search="none")
    assert len(damped["trace"]["decrement"]) == damped["iterations"]
    assert pure["objective"] == pytest.approx(damped["objective"], rel=1e-8)
    conditions = [stage["hessian_condition"] for stage in damped["central_path"]]
    assert conditions[-1] > conditions[0]  # the barrier Hessian worsens as t grows
    gaps = [stage["objective"]-reference(scenario, corridor) for stage in damped["central_path"]]
    bounds = [stage["gap_bound"] for stage in damped["central_path"]]
    assert all(g <= b*(1+1e-6)+1e-12 for g, b in zip(gaps, bounds, strict=True))
    with pytest.raises(ValueError):
        solve_barrier(problem, "newton", line_search="exact")


@pytest.mark.parametrize("method,search", [("gradient", "wolfe"), ("coordinate", "armijo")])
def test_first_order_variants_reach_the_optimum_on_a_small_case(method, search):
    scenario, corridor = case(intervals=10, duration=10.0)
    expected = 12*10**2/(10*(10**2-1))
    trajectory, records = solve_easy_barrier(scenario, corridor, method, line_search=search)
    assert records[0]["objective"] == pytest.approx(expected, rel=1e-3)
    assert verify(scenario, corridor, BUILDINGS, trajectory)["independent_feasible"]


def test_active_set_method_matches_the_qp_and_certifies_its_working_set():
    from safe_skies.verification import kkt_certificate

    scenario, corridor = limited()
    problem = ReducedProblem(scenario, corridor, 0)
    z, record = solve_active_set(problem)
    assert record["status"] == "optimal" and record["max_violation"] <= 1e-9
    assert record["objective"] == pytest.approx(reference(scenario, corridor), rel=1e-7)
    assert record["working_set_size"] > 0  # the acceleration limit really binds
    trajectory = {"acceleration_m_s2": problem.accelerations(z)[None]}
    assert kkt_certificate(scenario, corridor, trajectory, 0)["certified"]


def test_active_set_on_an_unconstrained_case_stops_with_an_empty_working_set():
    scenario, corridor = case(intervals=10, duration=10.0)
    _, record = solve_active_set(ReducedProblem(scenario, corridor, 0))
    assert record["status"] == "optimal" and record["working_set_size"] == 0
    assert record["objective"] == pytest.approx(12*10**2/(10*(10**2-1)), rel=1e-9)


def test_active_set_reports_its_budget():
    scenario, corridor = limited()
    _, record = solve_active_set(ReducedProblem(scenario, corridor, 0), max_iterations=1)
    assert record["status"] == "iteration_limit" and record["iterations"] == 1
