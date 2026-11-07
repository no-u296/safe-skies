"""Reconstruct cached OSM footprints; keep unknown heights explicitly unknown."""

import math
import re
from collections import Counter

import numpy as np
from shapely import make_valid, transform
from shapely.errors import GEOSException
from shapely.geometry import LineString, MultiPolygon, Polygon, mapping
from shapely.ops import polygonize, unary_union


def parse_height(value):
    if value is None:
        return None
    match = re.fullmatch(r"\s*(\d+(?:\.\d+)?)\s*(m|metres|meters|ft|feet|')?\s*",
                         str(value), flags=re.IGNORECASE)
    if not match:
        return None
    height = float(match[1]) * (0.3048 if (match[2] or "").lower() in {"ft", "feet", "'"} else 1)
    return height if math.isfinite(height) and height > 0 else None


def building_height(tags, metres_per_level=3.0):
    height = parse_height(tags.get("height"))
    if height is not None:
        return height, "height_tag"
    try:
        levels = float(tags.get("building:levels", "nan"))
    except (TypeError, ValueError):
        levels = float("nan")
    if math.isfinite(levels) and levels > 0:
        return levels * metres_per_level, "levels_assumption"
    return None, "unknown"


def polygonal(geometry):
    if isinstance(geometry, (Polygon, MultiPolygon)):
        return geometry
    parts = [p for p in getattr(geometry, "geoms", []) if isinstance(p, (Polygon, MultiPolygon))]
    return unary_union(parts) if parts else Polygon()


def relation_polygon(element):
    rings, member_ids = {"outer": [], "inner": []}, []
    for member in element.get("members", []):
        if member.get("type") != "way":
            continue
        role = member.get("role", "") or "outer"
        if role not in rings:
            continue
        if any(p is None for p in member.get("geometry", [])):
            raise ValueError("Gap in relation member geometry")
        coords = [(p["lon"], p["lat"]) for p in member.get("geometry", [])]
        if len(coords) < 2:
            raise ValueError("Missing relation member geometry")
        rings[role].append(LineString(coords))
        member_ids.append(member["ref"])
    if not rings["outer"]:
        raise ValueError("No outer rings")
    outer = list(polygonize(rings["outer"]))
    inner = list(polygonize(rings["inner"]))
    # Reject incomplete linework rather than inventing closures across gaps.
    for role, polygons in (("outer", outer), ("inner", inner)):
        boundary = unary_union([p.boundary for p in polygons])
        if any(line.difference(boundary).length > 1e-10 for line in rings[role]):
            raise ValueError("Open/unassembled relation ring")
    shape = unary_union(outer).difference(unary_union(inner))
    return shape, member_ids


def reconstruct_buildings(payload, forward, origin, metres_per_level=3.0):
    if metres_per_level <= 0:
        raise ValueError("metres_per_level must be positive")
    elements = payload["elements"]
    features, issues, used_members = [], [], set()
    repairs = 0
    suppressed = 0

    def project(coords):
        px, py = forward.transform(coords[:, 0], coords[:, 1])
        return np.column_stack((px-origin[0], py-origin[1]))

    ordered = sorted(elements, key=lambda e: (e["type"] != "relation", e["id"]))
    for element in ordered:
        tags = element.get("tags", {})
        if "building" not in tags or tags["building"] == "no":
            continue
        identity = f"{element['type']}/{element['id']}"
        if element["type"] == "node":
            issues.append({"osm_id": identity, "reason": "Point-only building; no footprint"})
            continue
        if element["type"] == "way" and element["id"] in used_members:
            suppressed += 1
            continue
        members = []
        try:
            if element["type"] == "relation":
                if tags.get("type") != "multipolygon":
                    raise ValueError("Unsupported non-multipolygon building relation")
                shape, members = relation_polygon(element)
            else:
                if any(p is None for p in element.get("geometry", [])):
                    raise ValueError("Gap in building way geometry")
                coords = [(p["lon"], p["lat"]) for p in element.get("geometry", [])]
                if len(coords) < 4 or coords[0] != coords[-1]:
                    raise ValueError("Incomplete/open building way")
                shape = Polygon(coords)
            local = transform(shape, project)
            repaired = not local.is_valid
            local = polygonal(make_valid(local))
            if local.is_empty or local.area <= 0:
                raise ValueError("Empty or non-polygonal geometry")
            height, source = building_height(tags, metres_per_level)
            features.append({"type": "Feature", "geometry": mapping(local), "properties": {
                "osm_id": identity, "tags": tags, "height_m": height,
                "height_source": source, "geometry_repaired": repaired,
            }})
            repairs += int(repaired)
            used_members.update(members)
        except (ValueError, KeyError, TypeError, GEOSException) as error:
            issues.append({"osm_id": identity, "reason": str(error)})
    height_counts = Counter(f["properties"]["height_source"] for f in features)
    tags = [f["properties"]["tags"] for f in features]
    return {"type": "FeatureCollection", "coordinate_system": "local metres; not WGS84 GeoJSON",
            "features": features}, {
        "raw_elements": len(elements), "building_polygons": len(features),
        "suppressed_relation_member_ways": suppressed,
        "relation_member_way_ids": len(used_members), "repairs": repairs,
        "height_sources": dict(height_counts), "issues": issues,
        "tag_coverage": {
            "with_height_tag": sum("height" in t for t in tags),
            "with_levels_tag": sum("building:levels" in t for t in tags),
            "invalid_height_tags": sum("height" in t and parse_height(t["height"]) is None for t in tags),
            "invalid_levels_tags": sum("building:levels" in t and
                                       building_height({"building:levels": t["building:levels"]})[0] is None
                                       for t in tags),
        },
        "metres_per_level_assumption": metres_per_level,
        "unknown_height_policy": "null; no assumed safety ceiling",
    }
