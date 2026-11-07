"""Deterministic route selection and local-metre coordinates for real instances."""

import gzip
import hashlib
import json
import math
from functools import lru_cache
from pathlib import Path

from pyproj import Transformer


def load_routes(path):
    path = Path(path)
    opener = gzip.open if path.suffix == ".gz" else open
    with opener(path, "rt") as stream:
        return json.load(stream)


def coordinates(stop):
    lat, lng = float(stop["lat"]), float(stop["lng"])
    if not (math.isfinite(lat) and math.isfinite(lng) and -80 <= lat <= 84
            and -180 <= lng <= 180):
        raise ValueError("Invalid coordinates or outside supported UTM latitude range")
    return lat, lng


@lru_cache(maxsize=120)
def projection(epsg):
    return (Transformer.from_crs(4326, epsg, always_xy=True),
            Transformer.from_crs(epsg, 4326, always_xy=True))


def local_frame(depot):
    lat, lng = coordinates(depot)
    zone = min(60, int((lng + 180) // 6) + 1)
    epsg = (32600 if lat >= 0 else 32700) + zone
    forward, inverse = projection(epsg)
    origin = forward.transform(lng, lat)
    return epsg, forward, inverse, origin


def route_candidate(route_id, route, n, min_distance_m=100):
    stations = [(k, s) for k, s in route["stops"].items() if s["type"] == "Station"]
    if len(stations) != 1:
        raise ValueError("Expected exactly one station")
    depot_id, depot = stations[0]
    epsg, forward, inverse, origin = local_frame(depot)
    distinct = {}
    for stop_id, stop in sorted(route["stops"].items()):
        if stop["type"] != "Dropoff":
            continue
        lat, lng = coordinates(stop)
        if (lat, lng) == coordinates(depot):
            continue
        x, y = forward.transform(lng, lat)
        x, y = x - origin[0], y - origin[1]
        if math.hypot(x, y) < min_distance_m:
            continue
        item = {"stop_id": stop_id, "lat": lat, "lng": lng,
                "xy_m": [x, y], "distance_m": math.hypot(x, y)}
        distinct.setdefault((lat, lng), item)
    stops = sorted(distinct.values(), key=lambda s: (s["distance_m"], s["stop_id"]))[:n]
    if len(stops) < n:
        raise ValueError("Not enough distinct dropoffs")
    return {
        "route_id": route_id, "station_code": route["station_code"],
        "depot": {"stop_id": depot_id, "lat": depot["lat"], "lng": depot["lng"],
                  "xy_m": [0.0, 0.0]},
        "stops": stops, "crs_epsg": epsg, "origin_easting_northing_m": list(origin),
    }


def shortlist(routes, n=2, station_prefix="DLA", limit=10, min_distance_m=100):
    if n < 1:
        raise ValueError("n must be positive")
    candidates, rejected = [], []
    for route_id, route in sorted(routes.items()):
        if not route.get("station_code", "").startswith(station_prefix):
            continue
        try:
            candidates.append(route_candidate(route_id, route, n, min_distance_m))
        except (ValueError, KeyError, TypeError) as error:
            rejected.append({"route_id": route_id, "reason": str(error)})
    candidates.sort(key=lambda c: (c["stops"][-1]["distance_m"],
                                  sum(s["distance_m"] for s in c["stops"]), c["route_id"]))
    # Repeated service days can have identical coordinates; show distinct scenarios.
    unique, seen = [], set()
    for candidate in candidates:
        signature = (candidate["depot"]["lat"], candidate["depot"]["lng"],
                     tuple((s["lat"], s["lng"]) for s in candidate["stops"]))
        if signature not in seen:
            unique.append(candidate)
            seen.add(signature)
    return unique[:limit], {"eligible_routes": len(candidates), "rejected_routes": rejected,
                            "min_stop_distance_m_assumption": min_distance_m,
                            "distinct_scenarios": len(unique)}


def make_instance(candidate, source_path, margin_m=250, min_distance_m=100):
    if margin_m <= 0:
        raise ValueError("margin_m must be positive")
    instance = dict(candidate)
    inverse = Transformer.from_crs(candidate["crs_epsg"], 4326, always_xy=True)
    points = [candidate["depot"], *candidate["stops"]]
    xs, ys = [p["xy_m"][0] for p in points], [p["xy_m"][1] for p in points]
    origin_x, origin_y = candidate["origin_easting_northing_m"]
    # Sample each edge; inverse projection need not have extrema at corners.
    low_x, high_x = min(xs) - margin_m, max(xs) + margin_m
    low_y, high_y = min(ys) - margin_m, max(ys) + margin_m
    boundary = []
    for index in range(101):
        fraction = index / 100
        x, y = low_x + fraction * (high_x-low_x), low_y + fraction * (high_y-low_y)
        boundary.extend([(x, low_y), (x, high_y), (low_x, y), (high_x, y)])
    lnglat = [inverse.transform(x+origin_x, y+origin_y) for x, y in boundary]
    digest = hashlib.sha256(Path(source_path).read_bytes()).hexdigest()
    instance.update({
        "schema_version": 1, "status": "proposed_data_instance_not_flight_plan",
        "source_file": str(source_path), "source_sha256": digest,
        "selection_rule": "Nearest distinct stops per route; rank routes by farthest selected distance",
        "min_stop_distance_m_assumption": min_distance_m,
        "margin_m": margin_m, "horizontal_units": "metres",
        "bbox_south_west_north_east": [min(p[1] for p in lnglat), min(p[0] for p in lnglat),
                                       max(p[1] for p in lnglat), max(p[0] for p in lnglat)],
        "unresolved": ["flight altitude", "launch pads/timing", "physical limits", "horizon",
                       "separation distance", "missing building heights", "corridor"],
    })
    # Local file location/checksum (gzip headers embed timestamps) must not change the ID.
    identity = json.dumps({k: v for k, v in instance.items()
                           if k not in ("source_file", "source_sha256")}, sort_keys=True).encode()
    instance["instance_id"] = f"{candidate['station_code'].lower()}-n{len(candidate['stops'])}-" + hashlib.sha256(identity).hexdigest()[:10]
    return instance
