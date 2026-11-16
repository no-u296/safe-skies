"""Coordinated SCP: separation repair, refinement, coincident points, re-timing, failure."""

import copy

import numpy as np
import pytest

from safe_skies.planning import MIN_CELL_INTERVALS, retime_launch
from safe_skies.scp import coordinate, pair_fallback, separation_directions, solve_scp
from safe_skies.solvers import solve_independent
from safe_skies.verification import verify


def crossing_case(intervals=30, duration=30.0, y_half=20.0, z=(25.0, 40.0), offset=1.0):
    """Two drones swapping ends of a box; independent solves pass within `offset` metres."""
    scenario = {"starts_m": [[0, 0, 30], [100, offset, 30]],
                "goals_m": [[100, 0, 30], [0, offset, 30]],
                "dt_s": duration/intervals,
                "config": {"intervals": intervals, "solver": "CLARABEL",
                           "velocity_component_limit_m_s": 20,
                           "acceleration_component_limit_m_s2": 5,
                           "building_vertical_margin_m": 1, "separation_m": 10,
                           "verification_tolerance": 1e-4, "scp_max_iterations": 30}}
    corridor = {"lower_m": [-20, -y_half, z[0]], "upper_m": [120, y_half, z[1]]}
    buildings = {"features": [{"properties": {"modeled_height_m": 1}}]}
    return scenario, corridor, buildings


def test_head_on_conflict_is_repaired_at_a_small_extra_cost():
    scenario, corridor, buildings = crossing_case()
    baseline, records = solve_independent(scenario, corridor)
    assert not verify(scenario, corridor, buildings, baseline)["separation_satisfied"]
    trajectory, history, summary = solve_scp(scenario, corridor, baseline)
    report = verify(scenario, corridor, buildings, trajectory)
    assert summary["converged"] and report["joint_feasible"]
    independent = sum(r["objective"] for r in records)
    assert report["objective_recomputed"] >= independent-1e-6
    assert history and all("status" in h for h in history)


def test_between_knot_collision_is_found_by_refinement_and_coincident_points_are_handled():
    # Odd interval count: the symmetric head-on crossing happens mid-interval with the two
    # drones exactly coincident, while every knot is far apart (no initial samples there).
    scenario, corridor, buildings = crossing_case(intervals=5, duration=30.0, offset=0.0)
    scenario["config"]["scp_activity_buffer_m"] = 0.1
    baseline, _ = solve_independent(scenario, corridor)
    knots = np.linalg.norm(baseline["position_m"][0]-baseline["position_m"][1], axis=1)
    assert knots.min() > 10.1
    assert verify(scenario, corridor, buildings, baseline)["pairwise_minima"][0][
        "minimum_distance_m"] < 1e-6
    trajectory, _, summary = solve_scp(scenario, corridor, baseline)
    assert summary["refinement_rounds"] >= 1
    assert verify(scenario, corridor, buildings, trajectory)["joint_feasible"]


def test_separation_directions_are_finite_for_coincident_references():
    scenario, _, _ = crossing_case()
    fallback = pair_fallback(scenario, 0, 1)
    directions = separation_directions(np.array([[0.0, 0, 0], [3.0, 4, 0]]), fallback)
    assert np.isfinite(directions).all()
    assert np.allclose(directions[0], fallback) and np.allclose(directions[1], [0.6, 0.8, 0])
    # With relative motion along x, a coincident pair is pushed sideways (along y), not along x.
    sideways = separation_directions(np.zeros((1, 3)), fallback, np.array([[2.0, 0, 0]]))
    assert np.allclose(np.abs(sideways[0]), [0, 1, 0])
    vertical = separation_directions(np.zeros((1, 3)), fallback, np.array([[0.0, 0, 3]]))
    assert np.isfinite(vertical).all() and abs(vertical[0][2]) < 1e-12
    same = copy.deepcopy(scenario)
    same["starts_m"][1] = same["starts_m"][0]
    assert np.allclose(pair_fallback(same, 0, 1), [1, 0, 0])


def test_unresolvable_conflict_is_reported_not_faked():
    # A 2 m x 2 m tube: two drones cannot pass each other 10 m apart anywhere.
    scenario, corridor, buildings = crossing_case(y_half=1.0, z=(29.0, 31.0), offset=0.5)
    scenario["config"]["scp_max_iterations"] = 15
    baseline, _ = solve_independent(scenario, corridor)
    trajectory, _, summary = solve_scp(scenario, corridor, baseline)
    assert not summary["converged"] and not summary["separation_satisfied"]
    assert not verify(scenario, corridor, buildings, trajectory)["joint_feasible"]
    result = coordinate(scenario, corridor)  # no cell chain, so no re-timing either
    assert not result["feasible"]
    assert result["candidates"][0]["status"] == "not_separated"


def test_retime_launch_preserves_horizon_and_minimum_cell_intervals():
    cells = [{"phase": "takeoff"}, {"phase": "transit"}, {"phase": "transit"},
             {"phase": "landing"}]
    ids = np.repeat(np.arange(4), [7, 20, 9, 7]).tolist()
    corridors = {"kind": "fixed_convex_cell_chains", "drone_cells": [cells, cells],
                 "interval_cell_ids": [ids, ids]}
    shifted = retime_launch(corridors, 1, 10)
    counts = np.bincount(shifted["interval_cell_ids"][1], minlength=4)
    assert counts.sum() == len(ids) and counts[0] == 17 and counts.min() >= MIN_CELL_INTERVALS
    assert shifted["interval_cell_ids"][1] == sorted(shifted["interval_cell_ids"][1])
    assert shifted["interval_cell_ids"][0] == ids and corridors["interval_cell_ids"][1] == ids
    assert shifted["launch_delay_intervals"] == [0, 10]
    with pytest.raises(ValueError, match="Not enough"):
        retime_launch(corridors, 0, 100)
    with pytest.raises(ValueError):
        retime_launch(corridors, 0, -1)



def test_separation_multipliers_are_nonnegative_and_price_the_conflict():
    from safe_skies.scp import JointProblem, initial_samples, separation_multipliers

    scenario, corridor, _ = crossing_case()
    baseline, _ = solve_independent(scenario, corridor)
    trajectory, _, summary = solve_scp(scenario, corridor, baseline)
    assert summary["converged"]
    samples = initial_samples(trajectory, scenario["dt_s"], 10.0, 5.0)
    joint = JointProblem(scenario, corridor, samples)
    joint.solve(trajectory, 1e3, 1e7, "CLARABEL")
    multipliers = separation_multipliers(joint)[(0, 1)]
    assert np.all(multipliers >= -1e-8) and multipliers.sum() > 0  # the crossing costs effort


def test_stalled_scp_exits_early_with_a_reason():
    scenario, corridor, _ = crossing_case(y_half=1.0, z=(29.0, 31.0), offset=0.5)
    scenario["config"]["scp_max_iterations"] = 60
    baseline, _ = solve_independent(scenario, corridor)
    _, history, summary = solve_scp(scenario, corridor, baseline)
    assert not summary["separation_satisfied"]
    assert len(history) < 60 and summary["reason"] != "iteration limit"
