"""Prepare a proposed two-drone data instance and separate cached-OSM previews."""

import argparse
import hashlib
import json
import subprocess
import sys
from pathlib import Path

from shapely.geometry import Point, shape

from safe_skies.data import load_routes, local_frame, make_instance, route_candidate, shortlist
from safe_skies.geometry import reconstruct_buildings
from safe_skies.preview import save_preview


def write_json(path, value):
    path.write_text(json.dumps(value, indent=2, allow_nan=False) + "\n")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--routes", type=Path, default=Path("data/raw/amazon/merged_route_data.json.gz"))
    parser.add_argument("--station-prefix", default="DLA")
    parser.add_argument("--n", type=int, default=2)
    parser.add_argument("--route-id")
    parser.add_argument("--min-distance-m", type=float, default=100)
    parser.add_argument("--margin-m", type=float, default=250)
    parser.add_argument("--osm-cache", type=Path, default=Path("data/raw/osm/sample-la"))
    parser.add_argument("--download", action="store_true", help="Fetch matching OSM area if not cached")
    args = parser.parse_args()
    if args.n < 1 or args.min_distance_m < 0 or args.margin_m <= 0:
        parser.error("n/margin must be positive and min-distance nonnegative")
    routes = load_routes(args.routes)
    candidates, audit = shortlist(routes, args.n, args.station_prefix,
                                  min_distance_m=args.min_distance_m)
    if not candidates:
        parser.error("No qualifying routes")
    candidate = (route_candidate(args.route_id, routes[args.route_id], args.n, args.min_distance_m)
                 if args.route_id else candidates[0])
    instance = make_instance(candidate, args.routes, args.margin_m, args.min_distance_m)
    directory = Path("data/processed") / instance["instance_id"]
    output = Path("outputs/phase1") / instance["instance_id"]
    directory.mkdir(parents=True, exist_ok=True)
    output.mkdir(parents=True, exist_ok=True)
    write_json(output / "shortlist.json", {"route_count": len(routes), "audit": audit,
                                          "candidates": candidates})
    bbox = instance["bbox_south_west_north_east"]
    needed_cache = Path("data/raw/osm") / instance["instance_id"]
    needed_cache.mkdir(parents=True, exist_ok=True)
    query = f'[out:json][timeout:60];nwr["building"]({",".join(map(str, bbox))});out body geom;'
    (needed_cache / "query.overpassql").write_text(query + "\n")
    fetch_command = (".venv/bin/python scripts/fetch_osm.py --bbox " + " ".join(map(str, bbox))
                     + f" --output {needed_cache}")
    (output / "fetch-buildings.sh").write_text("#!/usr/bin/env bash\nset -euo pipefail\n" + fetch_command + "\n")
    if args.download and not (needed_cache / "buildings.json").exists():
        result = subprocess.run([sys.executable, "scripts/fetch_osm.py", "--bbox",
                                 *map(str, bbox), "--output", str(needed_cache)], check=False)
        if result.returncode:
            raise SystemExit("Matching OSM download failed; rerun with --download when network access works.")
    points = [{**instance["depot"], "label": "Depot"},
              *[{**s, "label": f"Stop {i+1}"} for i, s in enumerate(instance["stops"])]]
    buildings = {"type": "FeatureCollection", "features": []}
    instance["buildings_status"] = "pending_matching_osm_download"
    matching_cache = needed_cache if (needed_cache / "buildings.json").exists() else args.osm_cache
    if (matching_cache / "buildings.json").exists():
        raw = (matching_cache / "buildings.json").read_bytes()
        metadata = json.loads((matching_cache / "manifest.json").read_text())
        assert hashlib.sha256(raw).hexdigest() == metadata["sha256"], "OSM checksum mismatch"
        payload = json.loads(raw)
        if payload.get("remark"):
            raise ValueError("Cached OSM response contains an error remark")
        south, west, north, east = metadata["bbox_south_west_north_east"]
        covered = south <= bbox[0] and west <= bbox[1] and north >= bbox[2] and east >= bbox[3]
        frame_depot = instance["depot"] if covered else {"lat": (south+north)/2, "lng": (west+east)/2}
        epsg, forward, inverse, origin = local_frame(frame_depot)
        collection, summary = reconstruct_buildings(payload, forward, origin)
        summary.update({"source_sha256": metadata["sha256"], "crs_epsg": epsg,
                        "origin_easting_northing_m": list(origin),
                        "covers_proposed_instance": covered})
        geometry_dir = directory if covered else Path("data/processed/osm-sample-la")
        geometry_dir.mkdir(parents=True, exist_ok=True)
        write_json(geometry_dir / "buildings.local.json", collection)
        write_json(geometry_dir / "summary.json", summary)
        if covered:
            buildings = collection
            instance["buildings_status"] = "geometry_prepared_heights_require_review"
            instance["osm_source_sha256"] = metadata["sha256"]
            instance["endpoint_building_overlap"] = {
                p["label"]: [f["properties"]["osm_id"] for f in buildings["features"]
                             if shape(f["geometry"]).covers(Point(p["xy_m"]))] for p in points}
        else:
            save_preview(Path("outputs/phase1/osm-sample-la"),
                         "Cached LA buildings · separate sample, not Amazon instance", collection)
        print(f"OSM: {summary['building_polygons']} reconstructed footprints; matching area: {covered}")
    write_json(directory / "instance.json", instance)
    title = f"{instance['station_code']} proposed {args.n}-drone locations"
    if not buildings["features"]:
        title += " · building data pending"
    save_preview(output / "locations", title, buildings, points)
    print(f"Proposed instance: {instance['instance_id']} ({instance['route_id']})")
    print("Stop distances (m):", [round(s["distance_m"], 2) for s in instance["stops"]])
    print(f"Instance: {directory / 'instance.json'}")
    print(f"Preview: {output / 'locations.html'}")
    if instance["buildings_status"].startswith("pending"):
        print("Matching building download required; run:", fetch_command)


if __name__ == "__main__":
    main()
