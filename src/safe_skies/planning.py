"""Height policies, nearby surface pads and fixed obstacle-free convex cell chains."""

import copy
import heapq
import math

import numpy as np
from pyproj import Transformer
from shapely.geometry import LineString, Point, Polygon, mapping, shape
from shapely.ops import nearest_points, unary_union
from shapely.prepared import prep

from safe_skies.geometry import building_height


def model_heights(buildings, config, overrides):
    """Never overwrite observed/levels-derived heights with manual assumptions."""
    modeled = copy.deepcopy(buildings)
    ids = {f["properties"]["osm_id"] for f in modeled["features"]}
    if set(overrides)-ids:
        raise ValueError("Height override references an unknown building ID")
    for feature in modeled["features"]:
        props = feature["properties"]
        value, source = building_height(props.get("tags", {}))
        # Preserve previously parsed heights for data fixtures without tags.
        if value is None and props.get("height_m") is not None:
            value, source = props["height_m"], props.get("height_source", "height_tag")
        editable = value is None
        identity = props["osm_id"]
        if identity in overrides and not editable:
            raise ValueError(f"{identity} has a recorded/levels-derived height and is read-only")
        if editable:
            value = overrides.get(identity, config["unknown_height_m"])
            source = "manual_override" if identity in overrides else "scenario_default"
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise ValueError(f"Invalid height for {identity}")
        if not math.isfinite(value) or not 0 < value <= 300:
            raise ValueError("Building heights must be finite and in (0, 300] metres")
        props.update(modeled_height_m=value, modeled_height_source=source,
                     height_editable=editable, height_assumed=editable)
    return modeled


def map_domain(instance):
    forward = Transformer.from_crs(4326, instance["crs_epsg"], always_xy=True)
    south, west, north, east = instance["bbox_south_west_north_east"]
    corners = [(west, south), (east, south), (east, north), (west, north)]
    origin = np.asarray(instance["origin_easting_northing_m"])
    boundary = []
    for i, a in enumerate(corners):
        b = corners[(i+1) % 4]
        for t in np.linspace(0, 1, 51, endpoint=False):
            lng, lat = np.asarray(a)*(1-t)+np.asarray(b)*t
            boundary.append(np.asarray(forward.transform(lng, lat))-origin)
    return Polygon(boundary).buffer(-2)


def inflated_obstacles(buildings, cfg):
    return [(f["properties"], shape(f["geometry"]).buffer(
        cfg["building_horizontal_margin_m"], join_style=2)) for f in buildings["features"]]


def pad_spacing(cfg):
    """Minimum distance between pads: `pad_spacing_m` if set, else the required separation.

    Endpoints are fixed rest states, so pads closer than D_safe make the coordinated problem
    infeasible at t = 0; a larger fixed spacing keeps pads identical across a D_safe sweep.
    """
    spacing = cfg.get("pad_spacing_m", cfg["separation_m"])
    if spacing < cfg["separation_m"]:
        raise ValueError("pad_spacing_m must be at least separation_m (pads are rest states)")
    return spacing


def choose_pad(reference, obstacles, domain, cfg, occupied=()):
    """Prefer nearest mapped free ground. OSM alone cannot establish lawn/access."""
    point = Point(reference)
    clearance = cfg["pad_radius_m"]+cfg["guide_clearance_m"]+0.1
    forbidden = unary_union([g.buffer(clearance, join_style=2) for _, g in obstacles])
    free = domain.buffer(-clearance).difference(forbidden)
    candidates = []
    if not free.is_empty:
        candidates.append(nearest_points(point, free)[1])
        # Candidate boundaries provide separated alternatives around the same depot.
        for radius in np.arange(0, cfg["pad_search_radius_m"]+1, 2):
            for angle in np.linspace(0, 2*np.pi, 96, endpoint=False):
                candidate = Point(reference+radius*np.array([np.cos(angle), np.sin(angle)]))
                if free.covers(candidate):
                    candidates.append(candidate)
            if candidates and any(all(c.distance(Point(p[:2])) >= pad_spacing(cfg)
                                     for p in occupied) for c in candidates):
                break
    candidates.sort(key=lambda p: (p.distance(point), p.x, p.y))
    for candidate in candidates:
        if candidate.distance(point) > cfg["pad_search_radius_m"]:
            continue
        if any(candidate.distance(Point(p[:2])) < pad_spacing(cfg) for p in occupied):
            continue
        return {"position_m": [candidate.x, candidate.y, 0.0],
                "surface": "nearby_free_ground_proxy", "owner_building_id": None,
                "reference_xy_m": list(reference), "offset_m": candidate.distance(point),
                "assumption": "Mapped free space; lawn, ownership and accessibility unverified"}
    # Last resort: a roof with room for the pad, without passing through another roof.
    owners = [(props, g) for props, g in obstacles if g.covers(point)]
    for props, geometry in sorted(owners, key=lambda item: item[0]["osm_id"]):
        roof = geometry.buffer(-cfg["building_horizontal_margin_m"]-cfg["pad_radius_m"]-0.5)
        if roof.is_empty:
            continue
        candidate = nearest_points(point, roof)[1]
        z = props["modeled_height_m"]
        if any(candidate.distance(Point(p[:2])) < pad_spacing(cfg) for p in occupied):
            continue
        if any(other["osm_id"] != props["osm_id"] and g.intersects(candidate.buffer(clearance))
               and other["modeled_height_m"]+cfg["building_vertical_margin_m"] > z
               for other, g in obstacles):
            continue
        return {"position_m": [candidate.x, candidate.y, z], "surface": "terrace_assumption",
                "owner_building_id": props["osm_id"], "reference_xy_m": list(reference),
                "offset_m": candidate.distance(point),
                "assumption": "Roof landing/launch surface assumed; no roof accessibility data"}
    raise ValueError("No separated free-ground pad or usable terrace within the endpoint policy")


def visibility_path(start, goal, blocked, domain, guide_clearance):
    """Deterministic visibility-graph preprocessing; cell choice is not in the QP."""
    inflated = unary_union([g.buffer(guide_clearance, join_style=2) for g in blocked])
    interior = prep(inflated.buffer(-1e-6))
    segments = [np.asarray(start), np.asarray(goal)]
    for polygon in getattr(inflated, "geoms", [inflated]):
        if polygon.is_empty:
            continue
        for ring in [polygon.exterior, *polygon.interiors]:
            for xy in ring.coords[:-1]:
                if domain.covers(Point(xy)):
                    segments.append(np.asarray(xy))
    nodes = np.unique(np.round(np.array(segments), 8), axis=0)
    # Keep start and goal at indices 0,1 regardless of vertex sorting.
    nodes = np.vstack((start, goal, nodes[np.all(np.linalg.norm(
        nodes[:, None, :]-np.array([start, goal])[None, :, :], axis=2) > 1e-6, axis=1)]))
    distance, previous = {0: 0.0}, {}
    queue, done = [(float(np.linalg.norm(nodes[0]-nodes[1])), 0.0, 0)], set()
    while queue:
        _, cost, i = heapq.heappop(queue)
        if i in done:
            continue
        if i == 1:
            path = [1]
            while path[-1] != 0:
                path.append(previous[path[-1]])
            return nodes[path[::-1]]
        done.add(i)
        for j in range(len(nodes)):
            if j in done or j == i:
                continue
            candidate_cost = cost+np.linalg.norm(nodes[j]-nodes[i])
            if candidate_cost >= distance.get(j, float("inf")):
                continue
            line = LineString([nodes[i], nodes[j]])
            if not domain.covers(line) or interior.intersects(line):
                continue
            distance[j], previous[j] = candidate_cost, i
            heuristic = np.linalg.norm(nodes[j]-nodes[1])
            heapq.heappush(queue, (candidate_cost+heuristic, candidate_cost, j))
    raise ValueError("No guide path within cached map coverage; enlarge the building query")


def prism(a, b, half_width, low, high, phase, owner=None):
    a, b = np.asarray(a), np.asarray(b)
    length = np.linalg.norm(b-a)
    u = (b-a)/length if length > 1e-8 else np.array([1., 0.])
    normal = np.array([-u[1], u[0]])
    center = (a+b)/2
    along = length/2+half_width
    polygon = Polygon([center+s*along*u+t*half_width*normal
                       for s, t in [(-1, -1), (1, -1), (1, 1), (-1, 1)]])
    matrix = np.array([np.r_[u, 0], np.r_[-u, 0], np.r_[normal, 0],
                       np.r_[-normal, 0], [0, 0, 1], [0, 0, -1]])
    rhs = [np.dot(u, center)+along, -np.dot(u, center)+along,
           np.dot(normal, center)+half_width, -np.dot(normal, center)+half_width, high, -low]
    return {"A": matrix.tolist(), "b": rhs, "footprint": mapping(polygon),
            "z_min_m": low, "z_max_m": high, "phase": phase,
            "contact_building_id": owner, "guide_length_m": max(length, high-low),
            "horizontal_length_m": length}


def certify_cell(cell, obstacles, domain, vertical_margin, tolerance=1e-7):
    footprint = shape(cell["footprint"])
    if not domain.buffer(tolerance).covers(footprint):
        return False
    for props, geometry in obstacles:
        height = props["modeled_height_m"]
        clearance = 0 if props["osm_id"] == cell.get("contact_building_id") else vertical_margin
        if cell["z_min_m"] >= height+clearance-tolerance:
            continue
        if footprint.intersects(geometry):
            return False
    return True


MIN_CELL_INTERVALS = 6


def retime_launch(corridors, drone, delay_intervals):
    """Return corridors where `drone` dwells `delay_intervals` longer in its takeoff cell.

    The intervals are taken one at a time from its currently longest transit cells, so the
    horizon is unchanged and every cell keeps at least MIN_CELL_INTERVALS. Cell geometry
    (and therefore every obstacle certificate) is untouched: only timing changes.
    """
    if isinstance(delay_intervals, bool) or not isinstance(delay_intervals, (int, np.integer)) \
            or delay_intervals < 0:
        raise ValueError("Launch delay must be a nonnegative whole number of intervals")
    if corridors.get("kind") != "fixed_convex_cell_chains":
        raise ValueError("Launch re-timing needs a cell-chain corridor")
    result = copy.deepcopy(corridors)
    cells = result["drone_cells"][drone]
    counts = np.bincount(result["interval_cell_ids"][drone], minlength=len(cells))
    transit = [i for i, cell in enumerate(cells) if cell["phase"] == "transit"]
    for _ in range(int(delay_intervals)):
        donor = max(transit, key=lambda i: (counts[i], -i), default=None)
        if donor is None or counts[donor] <= MIN_CELL_INTERVALS:
            raise ValueError("Not enough transit intervals to delay this launch")
        counts[donor] -= 1
        counts[0] += 1
    result["interval_cell_ids"][drone] = np.repeat(np.arange(len(cells)), counts).tolist()
    delays = list(result.get("launch_delay_intervals", [0]*len(result["drone_cells"])))
    delays[drone] += int(delay_intervals)
    result["launch_delay_intervals"] = delays
    return result


def prepare_corridor_scenario(instance, buildings, config, overrides=None):
    cfg = copy.deepcopy(config)
    for key, value in cfg.items():
        if isinstance(value, (int, float)) and (not math.isfinite(value) or value <= 0):
            raise ValueError(f"{key} must be finite and positive")
    if not isinstance(cfg["intervals"], int) or cfg["intervals"] < 10:
        raise ValueError("At least 10 integer intervals required")
    modeled = model_heights(buildings, cfg, overrides or {})
    obstacles = inflated_obstacles(modeled, cfg)
    domain = map_domain(instance)
    starts, goals, chains, assignments, paths = [], [], [], [], []
    altitudes = cfg.get("transit_altitudes_m")
    if altitudes is not None and len(altitudes) < len(instance["stops"]):
        raise ValueError("transit_altitudes_m needs one altitude per drone")
    for index, stop in enumerate(instance["stops"]):
        start = choose_pad(np.asarray(instance["depot"]["xy_m"]), obstacles, domain, cfg,
                           occupied=[p["position_m"] for p in starts])
        goal = choose_pad(np.asarray(stop["xy_m"]), obstacles, domain, cfg,
                          occupied=[p["position_m"] for p in goals])
        starts.append(start)
        goals.append(goal)
        # One shared transit band by default; `transit_altitudes_m` gives each drone its own
        # altitude lane (the fixed-lane heuristic the free-altitude solution is compared to).
        base = altitudes[index] if altitudes is not None else cfg["transit_altitude_m"]
        z = max(base, start["position_m"][2]+6, goal["position_m"][2]+6)
        low, high = z-cfg["transit_half_band_m"], z+cfg["transit_half_band_m"]
        if high > cfg["altitude_ceiling_m"]:
            raise ValueError("Terrace height exceeds scenario altitude budget")
        a, b = np.array(start["position_m"][:2]), np.array(goal["position_m"][:2])
        local_domain = domain.intersection(LineString([a, b]).buffer(180, cap_style=3))
        blocked = [g for props, g in obstacles
                   if props["modeled_height_m"]+cfg["building_vertical_margin_m"] > low
                   and g.intersects(local_domain)]
        path = visibility_path(a, b, blocked, local_domain, cfg["guide_clearance_m"])
        chain = [prism(a, a, cfg["pad_radius_m"], start["position_m"][2], high,
                       "takeoff", start["owner_building_id"])]
        for x, y in zip(path[:-1], path[1:], strict=True):
            line = LineString([x, y])
            clearance = min([line.distance(g) for g in blocked]+[100])
            width = min(cfg["corridor_half_width_m"], clearance/3,
                        line.distance(domain.boundary)/3)
            if width < 0.1:
                raise ValueError("Guide path has insufficient room for a continuous corridor")
            chain.append(prism(x, y, width, low, high, "transit"))
        chain.append(prism(b, b, cfg["pad_radius_m"], goal["position_m"][2], high,
                           "landing", goal["owner_building_id"]))
        for cell in chain:
            if not certify_cell(cell, obstacles, domain, cfg["building_vertical_margin_m"]):
                raise ValueError("Generated corridor failed obstacle/map certification")
        # Fix which cell each interval uses *before* optimizing: choosing cells inside the
        # optimizer would be combinatorial (non-convex). Reserve several intervals for every
        # cell, then distribute the rest by path length.
        counts = np.full(len(chain), MIN_CELL_INTERVALS, dtype=int)
        remaining = cfg["intervals"]-int(counts.sum())
        if remaining < 0:
            raise ValueError("Too few intervals for corridor; increase discretization and duration")
        weights = np.array([c["guide_length_m"] for c in chain])
        cap = cfg.get("allocation_ceiling_m")
        if cap is not None:
            # Allocate intervals as if the band topped out at `cap`, so a taller
            # free-altitude band keeps the same cell timing as the narrow band.
            weights = np.array([max(c["horizontal_length_m"], min(c["z_max_m"], cap)-c["z_min_m"])
                                for c in chain])
        raw = remaining*weights/weights.sum()
        counts += raw.astype(int)
        for index in np.argsort(-(raw-raw.astype(int)), kind="stable")[:cfg["intervals"]-counts.sum()]:
            counts[index] += 1
        assignments.append(np.repeat(np.arange(len(chain)), counts).tolist())
        chains.append(chain)
        paths.append(path.tolist())
    scenario = {"schema_version": 2, "source_instance": instance, "config": cfg,
                "dt_s": cfg["duration_s"]/cfg["intervals"],
                "starts_m": [p["position_m"] for p in starts],
                "goals_m": [p["position_m"] for p in goals],
                "start_pads": starts, "landing_pads": goals, "height_overrides_m": overrides or {},
                "launch_policy": "simultaneous separated surface pads; ground preferred, terrace fallback",
                "altitude_datum": "flat local ground z=0; terrace contact at modeled roof height"}
    corridors = {"schema_version": 2, "kind": "fixed_convex_cell_chains",
                 "drone_cells": chains, "interval_cell_ids": assignments,
                 "guide_paths_xy_m": paths, "map_domain": mapping(domain)}
    return scenario, modeled, corridors
