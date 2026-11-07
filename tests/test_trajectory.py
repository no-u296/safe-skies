"""Analytical QP checks and failures that knot-only validation would miss."""

import copy
import json
from pathlib import Path

import cvxpy as cp
import numpy as np
import pytest

from safe_skies.overhead import prepare_scenario
from safe_skies.solvers import build_drone_qp, control_effort, solve_independent
from safe_skies.verification import closest_approach, pairwise_separation, verify


def simple_case():
    scenario = {"starts_m": [[0, 0, 30]], "goals_m": [[10, 0, 30]], "dt_s": 1.0,
                "config": {"intervals": 10, "solver": "CLARABEL",
                           "velocity_component_limit_m_s": 100,
                           "acceleration_component_limit_m_s2": 100,
                           "building_vertical_margin_m": 5, "separation_m": 1,
                           "verification_tolerance": 1e-5}}
    corridor = {"lower_m": [-100, -100, 25], "upper_m": [100, 100, 60]}
    buildings = {"features": [{"properties": {"modeled_height_m": 20}}]}
    return scenario, corridor, buildings


def test_qp_matches_discrete_minimum_effort_and_verifier_rejects_corruption():
    scenario, corridor, buildings = simple_case()
    trajectory, records = solve_independent(scenario, corridor)
    # Rest-to-rest discrete double integrator, unconstrained control solution.
    expected = 12*10**2/(10*(10**2-1))
    assert records[0]["objective"] == pytest.approx(expected, rel=1e-7)
    report = verify(scenario, corridor, buildings, trajectory)
    assert report["joint_feasible"]
    assert report["objective_recomputed"] == pytest.approx(expected, rel=1e-7)
    broken = {k: value.copy() for k, value in trajectory.items()}
    broken["position_m"][0, 4, 0] += 0.1
    assert not verify(scenario, corridor, buildings, broken)["independent_feasible"]
    broken["position_m"][0, 4, 0] = np.nan
    assert "error" in verify(scenario, corridor, buildings, broken)


def test_unreachable_horizon_is_reported_without_fake_trajectory():
    scenario, corridor, _ = simple_case()
    scenario["config"]["velocity_component_limit_m_s"] = 0.1
    trajectory, records = solve_independent(scenario, corridor)
    assert trajectory is None
    assert records[0]["status"] == "infeasible"
    assert records[0]["objective"] is None
    json.dumps(records, allow_nan=False)


def test_between_knot_collision_and_accelerating_minimum():
    distance, time = closest_approach(np.array([-1., 0, 0]), np.array([2., 0, 0]),
                                     np.zeros(3), 1.0)
    assert distance == pytest.approx(0)
    assert time == pytest.approx(0.5)
    distance, time = closest_approach(np.array([1., 0, 0]), np.zeros(3),
                                     np.array([-2., 0, 0]), 2.0)
    assert distance == pytest.approx(0)
    assert time == pytest.approx(1.0)
    assert closest_approach(np.ones(3), np.zeros(3), np.zeros(3), 1)[0] == pytest.approx(3**0.5)


def test_full_verifier_finds_collision_when_all_knots_are_separated():
    scenario, corridor, buildings = simple_case()
    scenario["starts_m"] = [[-5, 0, 30], [5, 0, 30]]
    scenario["goals_m"] = [[5, 0, 30], [-5, 0, 30]]
    scenario["config"]["intervals"] = 3
    trajectory, _ = solve_independent(scenario, corridor)
    report = verify(scenario, corridor, buildings, trajectory)
    assert report["independent_feasible"]
    assert not report["joint_feasible"]
    assert report["pairwise_minima"][0]["knot_minimum_m"] > 1
    assert report["pairwise_minima"][0]["minimum_distance_m"] < 1e-6


def test_bezier_certificate_rejects_arc_with_safe_knots():
    scenario, corridor, buildings = simple_case()
    trajectory, _ = solve_independent(scenario, corridor)
    # Keep knot positions above the floor but push an interior Bezier control below it.
    trajectory["velocity_m_s"][0, 3, 2] = -20
    report = verify(scenario, corridor, buildings, trajectory)
    assert report["violations"]["corridor_m"] > 0
    assert not report["independent_feasible"]


def test_scenario_height_policy_launch_and_map_validation():
    config = json.loads(Path("configs/dla5-overhead.json").read_text())
    instance = {"schema_version": 1, "instance_id": config["instance_id"],
                "depot": {"xy_m": [0, 0]}, "stops": [{"xy_m": [100, 0]}, {"xy_m": [0, 100]}],
                "crs_epsg": 32611, "origin_easting_northing_m": [500000, 3762155],
                "bbox_south_west_north_east": [33, -118, 35, -116]}
    buildings = {"features": [{"properties": {"height_m": None}, "geometry": {
        "type": "Polygon", "coordinates": [[[0, 0], [1, 0], [1, 1], [0, 0]]]}}]}
    _, modeled, corridor = prepare_scenario(instance, buildings, config)
    assert modeled["features"][0]["properties"]["height_assumed"]
    assert corridor["lower_m"][2] == 25
    assert buildings["features"][0]["properties"]["height_m"] is None
    bad = copy.deepcopy(config)
    bad["unknown_height_m"] = 40
    with pytest.raises(ValueError, match="rooftop"):
        prepare_scenario(instance, buildings, bad)
    bad = copy.deepcopy(config)
    bad["start_offsets_xy_m"] = [[0, 0], [0, 0]]
    with pytest.raises(ValueError, match="separation"):
        prepare_scenario(instance, buildings, bad)
    bad = copy.deepcopy(config)
    bad["horizontal_padding_m"] = 200000
    with pytest.raises(ValueError, match="coverage"):
        prepare_scenario(instance, buildings, bad)


def test_pairwise_separation_finds_between_knot_minimum():
    """Head-on pass with a 2 m lateral offset; closest approach falls inside an interval."""
    dt, steps = 1.0, 10
    t = np.arange(steps+1)*dt
    p0 = np.column_stack((t, np.zeros_like(t), np.zeros_like(t)))
    p1 = np.column_stack((9-t, np.full_like(t, 2.0), np.zeros_like(t)))
    v0 = np.tile([1.0, 0, 0], (steps+1, 1))
    v1 = np.tile([-1.0, 0, 0], (steps+1, 1))
    p, v = np.stack((p0, p1)), np.stack((v0, v1))
    a = np.zeros((2, steps, 3))
    (pair,) = pairwise_separation(p, v, a, dt)
    assert pair["drones"] == [0, 1]
    assert pair["minimum_distance_m"] == pytest.approx(2.0)
    assert pair["time_s"] == pytest.approx(4.5)
    assert pair["knot_minimum_m"] == pytest.approx(np.hypot(1.0, 2.0))


def test_build_drone_qp_matches_independent_solve():
    """The shared per-drone model must reproduce the independent solver's result."""
    scenario, corridor, _ = simple_case()
    trajectory, records = solve_independent(scenario, corridor)
    p, _, a, constraints = build_drone_qp(scenario, corridor, 0)
    problem = cp.Problem(cp.Minimize(control_effort(a, scenario["dt_s"])), constraints)
    problem.solve(solver="CLARABEL", canon_backend=cp.SCIPY_CANON_BACKEND)
    assert problem.value == pytest.approx(records[0]["objective"], rel=1e-6)
    assert np.allclose(p.value, trajectory["position_m"][0], atol=1e-4)
