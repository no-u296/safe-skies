"""Import existing route files and write a compressed merged copy."""

import argparse
import gzip
import hashlib
import io
import json
import shutil
from datetime import datetime, timezone
from pathlib import Path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("training", type=Path)
    parser.add_argument("evaluation", type=Path)
    parser.add_argument("--output", type=Path, default=Path("data/raw/amazon"))
    parser.add_argument("--link", action="store_true", help="Link sources to avoid duplicate storage")
    args = parser.parse_args()

    sources = []
    merged = {}
    args.output.mkdir(parents=True, exist_ok=True)
    for split, source, filename, expected in (
        ("training", args.training, "route_data.json", 6112),
        ("evaluation", args.evaluation, "eval_route_data.json", 3072),
    ):
        with source.open() as stream:
            routes = json.load(stream)
        if not isinstance(routes, dict):
            raise ValueError(f"{source}: expected a route-ID dictionary")
        duplicates = merged.keys() & routes.keys()
        if duplicates:
            raise ValueError(f"Overlapping route IDs: {len(duplicates)}")
        for route_id, route in routes.items():
            if not isinstance(route, dict) or not isinstance(route.get("stops"), dict):
                raise ValueError(f"{source}: invalid stops for {route_id}")
        target = args.output / filename
        if source.resolve() != target.resolve():
            if args.link:
                target.symlink_to(source.resolve())
            else:
                shutil.copyfile(source, target)
        sources.append(
            {
                "split": split,
                "source_name": source.name,
                "local_file": filename,
                "sha256": hashlib.sha256(target.read_bytes()).hexdigest(),
                "bytes": target.stat().st_size,
                "routes": len(routes),
                "published_expected_routes": expected,
                "count_matches_published": len(routes) == expected,
            }
        )
        print(f"{split}: {len(routes)} routes (published count: {expected})")
        merged.update(routes)

    merged_path = args.output / "merged_route_data.json.gz"
    # Preserve source NaN zone IDs; normalization belongs in instance preparation.
    # mtime=0 and an empty stored filename keep the archive byte-for-byte reproducible.
    with open(merged_path, "wb") as raw, gzip.GzipFile(
            filename="", mode="wb", fileobj=raw, mtime=0) as binary, \
            io.TextIOWrapper(binary, encoding="utf-8") as stream:
        json.dump(merged, stream, separators=(",", ":"))
    manifest = {
        "prepared_at_utc": datetime.now(timezone.utc).isoformat(),
        "registry": "https://registry.opendata.aws/amazon-last-mile-challenges/",
        "sources": sources,
        "merged_routes": len(merged),
        "merged_sha256": hashlib.sha256(merged_path.read_bytes()).hexdigest(),
        "note": "Counts describe these local files; missing records are not synthesized.",
    }
    with (args.output / "manifest.json").open("w") as stream:
        json.dump(manifest, stream, indent=2)
        stream.write("\n")
    print(f"Merged: {len(merged)} routes -> {merged_path}")


if __name__ == "__main__":
    main()
