"""Numerical and geometry cases that can invalidate an optimization instance."""

import json

import pytest
from pyproj import Transformer
from shapely.geometry import shape

from safe_skies.data import local_frame, make_instance, route_candidate
from safe_skies.geometry import building_height, parse_height, reconstruct_buildings


def test_metric_frame_roundtrip_and_distinct_stop_selection(tmp_path):
    depot = {"type": "Station", "lat": 34.0, "lng": -118.0}
    route = {"station_code": "DLA1", "stops": {
        "depot": depot,
        "a": {"type": "Dropoff", "lat": 34.001, "lng": -118.0},
        "b": {"type": "Dropoff", "lat": 34.001, "lng": -118.0},
        "c": {"type": "Dropoff", "lat": 34.002, "lng": -118.0},
    }}
    candidate = route_candidate("route", route, 2)
    assert [s["stop_id"] for s in candidate["stops"]] == ["a", "c"]
    assert 110 < candidate["stops"][0]["distance_m"] < 112
    _, forward, inverse, origin = local_frame(depot)
    assert inverse.transform(*origin) == pytest.approx((-118.0, 34.0), abs=1e-9)
    source = tmp_path / "routes.json"
    source.write_text(json.dumps({"route": route}))
    instance = make_instance(candidate, source)
    south, west, north, east = instance["bbox_south_west_north_east"]
    for point in [candidate["depot"], *candidate["stops"]]:
        assert south < point["lat"] < north and west < point["lng"] < east
    assert make_instance(candidate, source)["instance_id"] == instance["instance_id"]
    # The ID identifies the instance content, not where or when the source file was saved.
    moved = tmp_path / "elsewhere.json"
    moved.write_text(json.dumps({"route": route}, indent=2))
    assert make_instance(candidate, moved)["instance_id"] == instance["instance_id"]
    with pytest.raises(ValueError):
        route_candidate("route", route, 3)


@pytest.mark.parametrize("value,expected", [("12 m", 12), ("10 ft", 3.048),
                                            ("-4", None), ("NaN", None), ("7;8", None)])
def test_height_units_and_invalid_values(value, expected):
    assert parse_height(value) == expected


def test_missing_heights_stay_unknown():
    assert building_height({}) == (None, "unknown")
    assert building_height({"height": "bad", "building:levels": "2"}) == (6, "levels_assumption")
    assert building_height({"height": "4 m", "building:levels": "2"}) == (4, "height_tag")


def geometry(coords):
    return [{"lon": x, "lat": y} for x, y in coords]


def test_segmented_relation_with_hole_and_no_double_counting():
    outer = [(0, 0), (4, 0), (4, 4), (0, 4), (0, 0)]
    inner = [(1, 1), (2, 1), (2, 2), (1, 2), (1, 1)]
    members = [
        {"type": "way", "ref": 1, "role": "outer", "geometry": geometry(outer[:3])},
        {"type": "way", "ref": 2, "role": "outer", "geometry": geometry(outer[2:])},
        {"type": "way", "ref": 3, "role": "inner", "geometry": geometry(inner)},
    ]
    relation = {"type": "relation", "id": 10, "tags": {"type": "multipolygon", "building": "yes"},
                "members": members}
    way = {"type": "way", "id": 3, "tags": {"building": "yes"}, "geometry": geometry(inner)}
    identity = Transformer.from_crs(4326, 4326, always_xy=True)
    collection, summary = reconstruct_buildings({"elements": [way, relation]}, identity, (0, 0))
    assert len(collection["features"]) == 1
    assert shape(collection["features"][0]["geometry"]).area == 15
    assert summary["height_sources"] == {"unknown": 1}


def test_open_way_is_reported_instead_of_silently_closed():
    way = {"type": "way", "id": 1, "tags": {"building": "yes"},
           "geometry": geometry([(0, 0), (1, 0), (1, 1)])}
    identity = Transformer.from_crs(4326, 4326, always_xy=True)
    collection, summary = reconstruct_buildings({"elements": [way]}, identity, (0, 0))
    assert not collection["features"]
    assert summary["issues"][0]["osm_id"] == "way/1"
