"""Exercise the actual local HTTP server, background solve and saved height edits."""

import json
import socket
import subprocess
import sys
import time
from urllib.error import HTTPError, URLError
from urllib.request import Request, urlopen

import pytest

from safe_skies.viewer import CACHE_LIMIT, ResultCache, cache_key


def test_result_cache_roundtrip_corruption_and_eviction(tmp_path):
    cache = ResultCache(tmp_path/"cache")
    assert cache.load("missing") is None
    cache.store("a", {"x": 1})
    assert cache.load("a") == {"x": 1}
    cache.path("a").write_text('{"x": ')           # a half-written file is a miss, not a crash
    assert cache.load("a") is None
    for i in range(CACHE_LIMIT+4):
        cache.store(f"k{i}", {"i": i})
    assert len(list((tmp_path/"cache").glob("*.json"))) == CACHE_LIMIT
    assert not list((tmp_path/"cache").glob("*.tmp"))


def test_cache_key_changes_with_every_input():
    base = ({"id": 1}, {"b": 1}, {"duration_s": 240}, {}, "code")
    key = cache_key(*base)
    assert key == cache_key(*base)
    assert len({key, cache_key({"id": 2}, *base[1:]), cache_key(base[0], {"b": 2}, *base[2:]),
                cache_key(*base[:2], {"duration_s": 150}, *base[3:]),
                cache_key(*base[:3], {"x": 20}, "code"), cache_key(*base[:4], "other")}) == 6


def test_editor_http_edits_reoptimization_and_validation(tmp_path):
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        port = sock.getsockname()[1]
    process = subprocess.Popen(
        [sys.executable, "scripts/viewer.py", "--config", "configs/dla5-corridors.json",
         "--output", str(tmp_path), "--port", str(port)], stdout=subprocess.PIPE,
        stderr=subprocess.PIPE, text=True)
    base = f"http://127.0.0.1:{port}"

    def get(path):
        with urlopen(base+path, timeout=5) as response:
            return json.load(response)

    def wait_complete():
        deadline = time.monotonic()+180
        while time.monotonic() < deadline:
            try:
                status = get("/api/status")
                if status["status"] in ("complete", "failed"):
                    assert status["status"] == "complete", status
                    return get("/api/state")
            except URLError:
                pass
            time.sleep(0.1)
        raise AssertionError("Viewer did not finish the small offline solve")

    def post(body):
        request = Request(base+"/api/solve", data=json.dumps(body).encode(),
                          headers={"Content-Type": "application/json"})
        with urlopen(request, timeout=5) as response:
            assert response.status == 202
            return json.load(response)

    try:
        original = wait_complete()
        with urlopen(base+"/", timeout=5) as response:
            assert b"Apply edits &amp; optimize" in response.read()
        features = original["buildings"]["features"]
        unknown = [f for f in features if f["properties"]["height_editable"]]
        known = next(f for f in features if not f["properties"]["height_editable"])
        with pytest.raises(HTTPError) as error:
            post({"overrides": {known["properties"]["osm_id"]: 50}})
        assert error.value.code == 400
        # A multi-building +5 m request must persist and produce a fresh solver result.
        overrides = {f["properties"]["osm_id"]: f["properties"]["modeled_height_m"]+5 for f in unknown}
        accepted = post({"overrides": overrides, "duration_s": 150})
        assert accepted["status"] == "running"
        running = get("/api/state")
        assert running["status"] == "running" and running["result"] is None
        edited = wait_complete()
        assert edited["revision"] == original["revision"]+1
        assert edited["result"]["cache"]["hit"] is False
        assert edited["result"]["verification"]["independent_feasible"]
        modes = edited["result"]["modes"]
        assert set(modes) == {"independent", "coordinated"}, edited["result"].get("coordination_error")
        assert modes["coordinated"]["verification"]["joint_feasible"]
        assert edited["result"]["metrics"]["price_of_realism_pct"] is not None
        assert edited["overrides"] == overrides
        assert json.loads((tmp_path/"height-overrides.json").read_text()) == overrides
        for f in edited["buildings"]["features"]:
            if f["properties"]["height_editable"]:
                assert f["properties"]["modeled_height_m"] == 25
                assert f["properties"]["modeled_height_source"] == "manual_override"
        # Re-applying identical edits is answered from the on-disk cache, with no solve.
        again = post({"overrides": overrides, "duration_s": 150})
        assert again["status"] == "complete"
        cached = get("/api/state")
        assert cached["revision"] == edited["revision"]+1 and cached["result"]["cache"]["hit"] is True
        assert cached["result"]["metrics"] == edited["result"]["metrics"]
        assert list((tmp_path/"cache").glob("*.json"))
        with pytest.raises(HTTPError) as error:
            post({"overrides": {}, "duration_s": 0})
        assert error.value.code == 400
        with pytest.raises(HTTPError) as error:
            get("/../../pyproject.toml")
        assert error.value.code == 404
        with urlopen(base+"/?cachebust=1", timeout=5) as response:   # query strings are ignored
            assert response.status == 200
    finally:
        process.terminate()
        process.communicate(timeout=10)
    # A fresh server on the same output directory restores the last edits instantly from the cache.
    process = subprocess.Popen(
        [sys.executable, "scripts/viewer.py", "--config", "configs/dla5-corridors.json",
         "--output", str(tmp_path), "--port", str(port)], stdout=subprocess.PIPE,
        stderr=subprocess.PIPE, text=True)
    try:
        restored = wait_complete()
        assert restored["result"]["cache"]["hit"] is True
        assert restored["overrides"] == overrides
    finally:
        process.terminate()
        process.communicate(timeout=10)
