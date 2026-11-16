"""Select farther, building-constrained real stops using the expanded DLA5 cache.

`--n 3` (default) rebuilds the tracked main instance `dla5-urban-n3`. `--n 5` writes
`dla5-urban-n5`: the same ranking and spacing rule, so its first three stops are exactly the
n3 stops (nested stop sets, as the experiments require).
"""

import argparse
import hashlib
import json
from pathlib import Path

from shapely.geometry import LineString, Point, shape

from safe_skies.data import load_routes, local_frame
from safe_skies.geometry import reconstruct_buildings
from safe_skies.planning import map_domain


def prepare(n=3):
    base = json.loads(Path("data/processed/dla5-n2-87ff14688b/instance.json").read_text())
    cache = Path("data/raw/osm/dla5-expanded")
    if not (cache/"buildings.json").exists():
        raise ValueError("Expanded cache missing. Run the fetch command in docs/phase3-status.md")
    raw = (cache/"buildings.json").read_bytes()
    manifest = json.loads((cache/"manifest.json").read_text())
    if hashlib.sha256(raw).hexdigest() != manifest["sha256"]:
        raise ValueError("Expanded cache checksum mismatch")
    payload = json.loads(raw)
    if payload.get("remark"):
        raise ValueError("Incomplete expanded OSM response")
    _, forward, _, origin = local_frame(base["depot"])
    buildings, summary = reconstruct_buildings(payload, forward, origin)
    base["bbox_south_west_north_east"] = manifest["bbox_south_west_north_east"]
    domain = map_domain(base).buffer(-25)
    route = load_routes(base["source_file"])[base["route_id"]]
    candidates = []
    geometries = [shape(f["geometry"]) for f in buildings["features"]]
    for identity, stop in sorted(route["stops"].items()):
        if stop["type"] != "Dropoff":
            continue
        x, y = forward.transform(stop["lng"], stop["lat"])
        xy = [x-origin[0], y-origin[1]]
        distance = Point(xy).distance(Point(0, 0))
        if not 600 <= distance <= 1800 or not domain.covers(Point(xy)):
            continue
        line = LineString([(0, 0), xy])
        hits = sum(line.intersects(g) for g in geometries)
        candidates.append({"stop_id": identity, "lat": stop["lat"], "lng": stop["lng"],
                           "xy_m": xy, "distance_m": distance,
                           "direct_footprint_intersections": hits})
    candidates.sort(key=lambda s: (-s["direct_footprint_intersections"], s["distance_m"], s["stop_id"]))
    selected = []
    for stop in candidates:
        if all(Point(stop["xy_m"]).distance(Point(s["xy_m"])) >= 150 for s in selected):
            selected.append(stop)
        if len(selected) == n:
            break
    if len(selected) < n:
        raise ValueError(f"Expanded cache does not contain {n} suitable separated real stops")
    base.update(instance_id=f"dla5-urban-n{n}", stops=selected,
                osm_source_sha256=manifest["sha256"],
                selection_rule="Same real route; 600–1800 m away; maximize direct footprint intersections;"
                               " deterministic ties; minimum 150 m between selected stops",
                buildings_status="geometry_prepared", status="building_constrained_data_instance",
                endpoint_building_overlap={}, unresolved=[])
    summary.update(source_sha256=manifest["sha256"], covers_proposed_instance=True,
                   crs_epsg=base["crs_epsg"], origin_easting_northing_m=list(origin))
    directory = Path(f"data/processed/dla5-urban-n{n}")
    directory.mkdir(parents=True, exist_ok=True)
    for name, value in (("instance.json", base), ("buildings.local.json", buildings),
                        ("summary.json", summary), ("candidate-audit.json", candidates)):
        (directory/name).write_text(json.dumps(value, indent=2, allow_nan=False)+"\n")
    print("Selected real dropoffs:", [(s["stop_id"], round(s["distance_m"]),
                                      s["direct_footprint_intersections"]) for s in selected])
    print("Buildings:", summary["building_polygons"], summary["height_sources"])


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--n", type=int, default=3, help="number of stops/drones (3 or 5)")
    arguments = parser.parse_args()
    if arguments.n < 2:
        parser.error("--n must be at least 2")
    prepare(arguments.n)
