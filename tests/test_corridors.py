"""Obstacle, surface endpoint and height-edit regression cases."""

import copy
import json
from pathlib import Path

import numpy as np
import pytest
from shapely.geometry import Point, box, mapping

from safe_skies.planning import (
    certify_cell,
    choose_pad,
    inflated_obstacles,
    model_heights,
    prepare_corridor_scenario,
    visibility_path,
)
from safe_skies.solvers import solve_independent
from safe_skies.verification import verify


def feature(identity, geometry, tags):
    return {"type": "Feature", "geometry": mapping(geometry),
            "properties": {"osm_id": identity, "tags": tags, "height_m": None}}


def config():
    return json.loads(Path("configs/dla5-corridors.json").read_text())


def test_height_priority_overrides_multiple_and_provenance():
    buildings = {"features": [feature("a", box(0, 0, 1, 1), {"height": "8", "building:levels": "5"}),
                              feature("b", box(2, 0, 3, 1), {"building:levels": "3"}),
                              feature("c", box(4, 0, 5, 1), {}),
                              feature("d", box(6, 0, 7, 1), {"height": "bad"})]}
    modeled = model_heights(buildings, config(), {"c": 25, "d": 30})
    props = [f["properties"] for f in modeled["features"]]
    assert [p["modeled_height_m"] for p in props] == [8, 9, 25, 30]
    assert [p["height_editable"] for p in props] == [False, False, True, True]
    assert props[1]["modeled_height_source"] == "levels_assumption"
    assert all(f["properties"]["height_m"] is None for f in buildings["features"])
    for invalid in ({"a": 9}, {"b": 9}, {"missing": 9}, {"c": float("nan")},
                    {"c": -1}, {"c": True}, {"c": 301}):
        with pytest.raises(ValueError):
            model_heights(buildings, config(), invalid)


def test_ground_preferred_and_terrace_last_resort():
    cfg = config()
    owner = {"osm_id": "roof", "modeled_height_m": 20}
    obstacle = box(-10, -10, 10, 10)
    pad = choose_pad(np.array([0., 0.]), [(owner, obstacle)], box(-100, -100, 100, 100), cfg)
    assert pad["surface"] == "nearby_free_ground_proxy"
    assert pad["position_m"][2] == 0
    assert not obstacle.covers(Point(pad["position_m"][:2]))
    cfg["pad_search_radius_m"] = 2
    pad = choose_pad(np.array([0., 0.]), [(owner, obstacle)], box(-100, -100, 100, 100), cfg)
    assert pad["surface"] == "terrace_assumption"
    assert pad["position_m"][2] == 20
    assert pad["owner_building_id"] == "roof"


def test_visibility_path_bends_around_wall_and_stays_inside_map():
    obstacle = box(-5, -15, 5, 15)
    domain = box(-100, -100, 100, 100)
    path = visibility_path([-40, 0], [40, 0], [obstacle], domain, 3)
    assert len(path) >= 4
    from shapely.geometry import LineString
    for a, b in zip(path[:-1], path[1:], strict=True):
        assert not LineString([a, b]).intersects(obstacle)


def fixture_scenario():
    instance = {"instance_id": "synthetic-wall", "depot": {"xy_m": [-40, 0]},
                "stops": [{"xy_m": [40, 0]}], "crs_epsg": 32611,
                "origin_easting_northing_m": [500000, 3762155],
                "bbox_south_west_north_east": [33.99, -117.01, 34.01, -116.99]}
    buildings = {"features": [feature("wall", box(-5, -15, 5, 15), {})]}
    cfg = config()
    cfg.update(intervals=90, duration_s=90)
    return instance, buildings, cfg


def test_surface_flights_cells_and_edited_height_change_route():
    instance, buildings, cfg = fixture_scenario()
    scenario, modeled, corridors = prepare_corridor_scenario(instance, buildings, cfg)
    trajectory, _ = solve_independent(scenario, corridors)
    report = verify(scenario, corridors, modeled, trajectory)
    assert report["independent_feasible"]
    assert np.max(np.abs(trajectory["position_m"][0, :, 1])) > 15
    assert np.min(trajectory["position_m"][0, :, 2]) == pytest.approx(0, abs=1e-6)
    assert np.max(trajectory["position_m"][0, :, 2]) >= 8
    assert corridors["drone_cells"][0][0]["phase"] == "takeoff"
    assert corridors["drone_cells"][0][-1]["phase"] == "landing"
    lower_scenario, lower_buildings, lower_corridors = prepare_corridor_scenario(
        instance, buildings, cfg, {"wall": 3})
    assert len(lower_corridors["guide_paths_xy_m"][0]) == 2
    lower_trajectory, _ = solve_independent(lower_scenario, lower_corridors)
    assert verify(lower_scenario, lower_corridors, lower_buildings, lower_trajectory)["independent_feasible"]
    assert np.max(np.abs(lower_trajectory["position_m"][0, :, 1])) < 1e-5
    # Raising the saved obstacle behind the verifier's back invalidates a previously safe cell.
    tampered = copy.deepcopy(lower_buildings)
    tampered["features"][0]["properties"]["modeled_height_m"] = 50
    assert not verify(lower_scenario, lower_corridors, tampered, lower_trajectory)["independent_feasible"]


def test_terrace_contact_exception_does_not_allow_underground_cells():
    _, buildings, cfg = fixture_scenario()
    buildings = model_heights(buildings, cfg, {})
    obstacles = inflated_obstacles(buildings, cfg)
    cell = {"footprint": mapping(box(-1, -1, 1, 1)), "z_min_m": 20,
            "contact_building_id": "wall"}
    assert certify_cell(cell, obstacles, box(-100, -100, 100, 100), 2)
    cell["z_min_m"] = 0
    assert not certify_cell(cell, obstacles, box(-100, -100, 100, 100), 2)
    cell["z_min_m"] = 20
    cell["contact_building_id"] = None
    assert not certify_cell(cell, obstacles, box(-100, -100, 100, 100), 2)


def test_altitude_lanes_pad_spacing_and_allocation_ceiling():
    instance, buildings, cfg = fixture_scenario()
    instance = copy.deepcopy(instance)
    instance["stops"] = [{"xy_m": [40, 0]}, {"xy_m": [40, 30]}]
    base, _, base_corridors = prepare_corridor_scenario(instance, buildings, cfg)
    # Fixed altitude lanes: each drone's transit band sits around its own altitude.
    lanes = {**cfg, "transit_altitudes_m": [10.0, 24.0]}
    _, _, lane_corridors = prepare_corridor_scenario(instance, buildings, lanes)
    bands = [{(c["z_min_m"], c["z_max_m"]) for c in cells if c["phase"] == "transit"}
             for cells in lane_corridors["drone_cells"]]
    assert bands[0] == {(8.0, 12.0)} and bands[1] == {(22.0, 26.0)}
    with pytest.raises(ValueError, match="one altitude per drone"):
        prepare_corridor_scenario(instance, buildings, {**cfg, "transit_altitudes_m": [10.0]})
    # Pads further apart than the separation when asked; never closer.
    spaced, _, _ = prepare_corridor_scenario(instance, buildings, {**cfg, "pad_spacing_m": 20.0})
    starts = np.array(spaced["starts_m"])
    assert np.linalg.norm(starts[0]-starts[1]) >= 20.0-1e-6
    with pytest.raises(ValueError, match="pad_spacing_m"):
        prepare_corridor_scenario(instance, buildings, {**cfg, "pad_spacing_m": 5.0})
    # A taller band with the narrow band's allocation ceiling keeps the same cell timing.
    tall = {**cfg, "transit_altitude_m": 19.0, "transit_half_band_m": 11.0,
            "allocation_ceiling_m": 12.0}
    _, _, tall_corridors = prepare_corridor_scenario(instance, buildings, tall)
    assert tall_corridors["interval_cell_ids"] == base_corridors["interval_cell_ids"]
    assert base["starts_m"] is not None
