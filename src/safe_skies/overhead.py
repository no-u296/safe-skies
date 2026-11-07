"""Overhead-box scenario: fixed above-rooftop convex corridor and hover endpoints.

The main surface-flight scenario lives in `planning.py`; this module is kept for the
earlier two-drone regression (`configs/dla5-overhead.json`)."""

import copy

import numpy as np
from pyproj import Transformer
from shapely.geometry import mapping, shape


def prepare_scenario(instance, buildings, config):
    if config["schema_version"] != 1 or instance["instance_id"] != config["instance_id"]:
        raise ValueError("Unsupported schema or mismatched instance")
    positive = ["unknown_height_m", "building_vertical_margin_m", "hover_altitude_m",
                "altitude_ceiling_m", "horizontal_padding_m", "duration_s",
                "velocity_component_limit_m_s", "acceleration_component_limit_m_s2",
                "separation_m", "verification_tolerance"]
    if any(not np.isfinite(config[k]) or config[k] <= 0 for k in positive):
        raise ValueError("Scenario parameters must be finite and positive")
    margin = config["building_horizontal_margin_m"]
    if not np.isfinite(margin) or margin < 0:
        raise ValueError("Building horizontal margin must be finite and nonnegative")
    intervals = config["intervals"]
    if isinstance(intervals, bool) or not isinstance(intervals, int) or intervals < 2:
        raise ValueError("At least two integer control intervals required")
    offsets = np.asarray(config["start_offsets_xy_m"], dtype=float)
    if offsets.shape != (len(instance["stops"]), 2) or not np.isfinite(offsets).all():
        raise ValueError("One finite XY start offset required per stop")
    starts = np.column_stack((offsets + instance["depot"]["xy_m"],
                              np.full(len(offsets), config["hover_altitude_m"])))
    goals = np.array([[*s["xy_m"], config["hover_altitude_m"]] for s in instance["stops"]])
    for points in (starts, goals):
        for i in range(len(points)):
            if any(np.linalg.norm(points[i]-p) < config["separation_m"]
                   for p in points[i+1:]):
                raise ValueError("Boundary hover positions violate separation")
    modeled = copy.deepcopy(buildings)
    if not modeled["features"]:
        raise ValueError("Matching building geometry required")
    for feature in modeled["features"]:
        props = feature["properties"]
        observed = props["height_m"]
        props["modeled_height_m"] = observed if observed is not None else config["unknown_height_m"]
        props["height_assumed"] = observed is None
        feature["geometry"] = mapping(shape(feature["geometry"]).buffer(margin))
    floor = max(f["properties"]["modeled_height_m"] for f in modeled["features"])
    floor += config["building_vertical_margin_m"]
    xy = np.vstack((starts, goals))[:, :2]
    lower = np.r_[xy.min(axis=0)-config["horizontal_padding_m"], floor]
    upper = np.r_[xy.max(axis=0)+config["horizontal_padding_m"], config["altitude_ceiling_m"]]
    if np.any(lower >= upper) or np.any(starts < lower) or np.any(goals < lower):
        raise ValueError("Hover endpoints/altitude ceiling incompatible with rooftop corridor")
    if np.any(starts > upper) or np.any(goals > upper):
        raise ValueError("Hover endpoints exceed corridor")
    # Reject a corridor extending beyond the queried map, rather than assume empty space.
    inverse = Transformer.from_crs(instance["crs_epsg"], 4326, always_xy=True)
    south, west, north, east = instance["bbox_south_west_north_east"]
    origin = np.asarray(instance["origin_easting_northing_m"])
    for x in (lower[0], upper[0]):
        for y in (lower[1], upper[1]):
            lon, lat = inverse.transform(*(origin + [x, y]))
            if not (west <= lon <= east and south <= lat <= north):
                raise ValueError("Corridor extends outside cached OSM coverage")
    corridor = {"schema_version": 1, "kind": "fixed_overhead_box",
                "lower_m": lower.tolist(), "upper_m": upper.tolist(),
                "A": np.vstack((-np.eye(3), np.eye(3))).tolist(),
                "b": np.r_[-lower, upper].tolist(),
                "interval_cell_ids": [0]*intervals,
                "certificate": "All quadratic Bezier controls inside the same convex box"}
    scenario = {"schema_version": 1, "source_instance": instance, "config": config,
                "starts_m": starts.tolist(), "goals_m": goals.tolist(),
                "dt_s": config["duration_s"]/intervals,
                "launch_policy": "simultaneous separated hover starts; active for full horizon",
                "altitude_datum": "flat local ground z=0; terrain unmodeled"}
    return scenario, modeled, corridor
