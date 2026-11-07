"""Cache raw OSM buildings for a small bounding box (south west north east)."""

import argparse
import hashlib
import json
from datetime import datetime, timezone
from pathlib import Path

from safe_skies.osm import ENDPOINTS, download_buildings


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bbox", type=float, nargs=4, required=True)
    parser.add_argument("--output", type=Path, default=Path("data/raw/osm/sample-la"))
    parser.add_argument("--endpoint", action="append", help="Override server; repeat for fallbacks")
    parser.add_argument("--attempts", type=int, default=2, help="Attempts per server")
    parser.add_argument("--timeout", type=float, default=90, help="Request timeout in seconds")
    args = parser.parse_args()
    if args.attempts < 1 or args.timeout <= 0:
        parser.error("attempts and timeout must be positive")
    south, west, north, east = args.bbox
    if not (-90 <= south < north <= 90 and -180 <= west < east <= 180):
        parser.error("Invalid bounding box; use south west north east")
    bbox = ",".join(map(str, args.bbox))
    query = f'[out:json][timeout:60];nwr["building"]({bbox});out body geom;'
    args.output.mkdir(parents=True, exist_ok=True)
    (args.output / "query.overpassql").write_text(query + "\n")
    try:
        raw, payload, endpoint = download_buildings(
            query, endpoints=args.endpoint or ENDPOINTS, attempts=args.attempts, timeout=args.timeout)
    except RuntimeError as error:
        raise SystemExit(f"OSM download failed; query saved for retry: {error}") from error
    (args.output / "buildings.json").write_bytes(raw)
    metadata = {
        "endpoint": endpoint,
        "bbox_south_west_north_east": args.bbox,
        "retrieved_at_utc": datetime.now(timezone.utc).isoformat(),
        "elements": len(payload["elements"]),
        "sha256": hashlib.sha256(raw).hexdigest(),
        "attribution": "© OpenStreetMap contributors",
        "license": "https://www.openstreetmap.org/copyright",
        "note": "Raw elements, not yet reconstructed/validated building polygons.",
    }
    (args.output / "manifest.json").write_text(json.dumps(metadata, indent=2) + "\n")
    print(f"Cached {len(payload['elements'])} OSM elements at {args.output}")


if __name__ == "__main__":
    main()
