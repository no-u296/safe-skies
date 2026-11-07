"""Exercise the actual local HTTP server, background solve and saved height edits."""

import json
import socket
import subprocess
import sys
import time
from urllib.error import HTTPError, URLError
from urllib.request import Request, urlopen

import pytest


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
        with pytest.raises(HTTPError) as error:
            post({"overrides": {}, "duration_s": 0})
        assert error.value.code == 400
        with pytest.raises(HTTPError) as error:
            get("/../../pyproject.toml")
        assert error.value.code == 404
    finally:
        process.terminate()
        process.communicate(timeout=10)
