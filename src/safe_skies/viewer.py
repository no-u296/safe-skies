"""Loopback-only editor serving local Plotly assets and background optimization jobs."""

import copy
import hashlib
import json
import os
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

from plotly.offline import get_plotlyjs
from shapely.geometry import shape
from shapely.ops import triangulate

from safe_skies.experiments import (
    load_inputs,
    run_coordinated_experiment,
    run_corridor_experiment,
    write_json,
)
from safe_skies.planning import model_heights


def building_meshes(buildings):
    groups = {}
    for feature in buildings["features"]:
        props = feature["properties"]
        group = props["modeled_height_source"]
        key = "manual" if group == "manual_override" else "unknown" if props["height_editable"] else "recorded"
        mesh = groups.setdefault(key, {k: [] for k in ("x", "y", "z", "i", "j", "k", "customdata")})

        def triangle(vertices):
            index = len(mesh["x"])
            for x, y, z in vertices:
                mesh["x"].append(x)
                mesh["y"].append(y)
                mesh["z"].append(z)
                mesh["customdata"].append(props["osm_id"])
            for k, value in zip(("i", "j", "k"), (index, index+1, index+2), strict=True):
                mesh[k].append(value)

        geometry = shape(feature["geometry"])
        height = props["modeled_height_m"]
        for polygon in getattr(geometry, "geoms", [geometry]):
            for tri in triangulate(polygon):
                if polygon.covers(tri):
                    triangle([(x, y, height) for x, y in list(tri.exterior.coords)[:3]])
            for ring in [polygon.exterior, *polygon.interiors]:
                for a, b in zip(list(ring.coords)[:-1], list(ring.coords)[1:], strict=True):
                    triangle([(*a, 0), (*b, 0), (*b, height)])
                    triangle([(*a, 0), (*b, height), (*a, height)])
    return groups


def as_lists(trajectory):
    return {k: v.tolist() for k, v in trajectory.items()}


def solve_for_viewer(instance, buildings, config, overrides, output):
    """Coordinated run for the viewer, falling back to the independent run if it fails.

    `result.trajectory/verification/corridors` hold what is shown by default (coordinated
    when verified); `result.modes` holds both solutions for the independent/coordinated toggle.
    """
    try:
        run = run_coordinated_experiment(instance, buildings, config, overrides, output/"run")
    except Exception as error:
        result = run_corridor_experiment(instance, buildings, config, overrides,
                                         output/"run-independent")
        result["coordination_error"] = str(error)
        result["modes"] = {"independent": {"trajectory": result["trajectory"],
                                           "verification": result["verification"],
                                           "corridors": result["corridors"]}}
        return result
    original = run["result"]["candidates"]
    modes = {"independent": {"trajectory": as_lists(run["baseline"]),
                             "verification": run["verification"]["independent"],
                             "corridors": json_corridors(output/"run"/"corridors-original.json")},
             "coordinated": {"trajectory": as_lists(run["result"]["trajectory"]),
                             "verification": run["verification"]["coordinated"],
                             "corridors": run["corridors"]}}
    return {"scenario": run["scenario"], "buildings": run["buildings"],
            "corridors": run["corridors"], "trajectory": modes["coordinated"]["trajectory"],
            "verification": modes["coordinated"]["verification"], "metrics": run["metrics"],
            "modes": modes, "candidates": original}


def json_corridors(path):
    return json.loads(Path(path).read_text())


# Modules whose code determines the optimization result; editing one invalidates cached runs.
SOLVER_SOURCES = ("planning.py", "scp.py", "solvers.py", "verification.py", "experiments.py",
                  "geometry.py", "overhead.py")
CACHE_LIMIT = 16


def code_fingerprint():
    here = Path(__file__).parent
    digest = hashlib.sha256()
    for name in SOLVER_SOURCES:
        path = here/name
        digest.update(name.encode())
        digest.update(path.read_bytes() if path.exists() else b"")
    return digest.hexdigest()


def cache_key(instance, buildings, config, overrides, fingerprint):
    """Everything that determines a solve: inputs, settings, height edits and solver code."""
    payload = {"instance": instance, "buildings": buildings, "config": config,
               "overrides": overrides, "code": fingerprint}
    return hashlib.sha256(json.dumps(payload, sort_keys=True, allow_nan=False).encode()).hexdigest()[:20]


class ResultCache:
    """One JSON file per solved (inputs, settings, edits, code) combination."""

    def __init__(self, directory):
        self.directory = Path(directory)

    def path(self, key):
        return self.directory/f"{key}.json"

    def load(self, key):
        try:
            return json.loads(self.path(key).read_text())
        except (OSError, ValueError):
            return None  # missing or half-written/corrupt: just re-solve

    def store(self, key, result):
        self.directory.mkdir(parents=True, exist_ok=True)
        target = self.path(key)
        temporary = target.with_suffix(".tmp")
        temporary.write_text(json.dumps(result, allow_nan=False))
        os.replace(temporary, target)  # atomic: a reader never sees a partial file
        entries = sorted(self.directory.glob("*.json"), key=lambda p: p.stat().st_mtime, reverse=True)
        for old in entries[CACHE_LIMIT:]:
            old.unlink(missing_ok=True)

    def touch(self, key):
        self.path(key).touch()  # keep recently reused entries out of the eviction tail


class Editor:
    def __init__(self, config_path, output):
        self.instance, self.buildings, self.config = load_inputs(config_path)
        self.output = Path(output)
        self.output.mkdir(parents=True, exist_ok=True)
        self.override_path = self.output/"height-overrides.json"
        self.overrides = json.loads(self.override_path.read_text()) if self.override_path.exists() else {}
        model_heights(self.buildings, self.config, self.overrides)
        self.lock = threading.Lock()
        self.revision, self.status, self.error, self.result = 0, "idle", None, None
        self.started_at = self.finished_at = None
        self.cache, self.fingerprint = ResultCache(self.output/"cache"), code_fingerprint()
        self.modeled = model_heights(self.buildings, self.config, self.overrides)
        self.meshes = building_meshes(self.modeled)

    def start(self, overrides, duration=None):
        # Validate before changing the existing result or accepting a job.
        if not isinstance(overrides, dict):
            raise ValueError("Expected building-ID to height object")
        config = copy.deepcopy(self.config)
        if duration is not None:
            if isinstance(duration, bool) or not isinstance(duration, (float, int)) or not 60 <= duration <= 600:
                raise ValueError("Flight duration must be 60–600 seconds")
            config["duration_s"] = float(duration)
            config["intervals"] = int(duration)
        modeled = model_heights(self.buildings, config, overrides)
        meshes = building_meshes(modeled)
        key = cache_key(self.instance, self.buildings, config, overrides, self.fingerprint)
        cached = self.cache.load(key)
        with self.lock:
            if self.status == "running":
                raise RuntimeError("An optimization job is already running")
            self.config = config
            self.revision += 1
            self.error = None
            self.overrides, self.modeled, self.meshes = copy.deepcopy(overrides), modeled, meshes
            write_json(self.override_path, overrides)
            self.started_at, self.finished_at = time.time(), None
            if cached is not None:
                cached["cache"] = {**cached.get("cache", {}), "hit": True, "key": key}
                self.result, self.status, self.finished_at = cached, "complete", time.time()
                self.cache.touch(key)
                return
            self.status, self.result = "running", None
        threading.Thread(target=self._solve, args=(config, copy.deepcopy(overrides), key),
                         daemon=True).start()

    def _solve(self, config, overrides, key):
        try:
            result = solve_for_viewer(self.instance, self.buildings, config, overrides, self.output)
            result["cache"] = {"hit": False, "key": key, "solved_at": time.time()}
            try:
                self.cache.store(key, result)
            except (OSError, ValueError) as error:  # a full disk must not lose the fresh result
                result["cache"]["error"] = str(error)
            with self.lock:
                self.result, self.status, self.finished_at = result, "complete", time.time()
        except Exception as error:
            with self.lock:
                self.status, self.error, self.finished_at = "failed", str(error), time.time()

    def snapshot(self, full=False):
        with self.lock:
            result = {"status": self.status, "revision": self.revision, "error": self.error,
                      "elapsed_s": (self.finished_at or time.time())-self.started_at
                      if self.started_at else 0.0}
            if full:
                result.update(instance=self.instance, config=self.config, buildings=self.modeled,
                              meshes=self.meshes, overrides=self.overrides, result=self.result)
            return result


def serve(config_path, output, port=8765):
    editor = Editor(config_path, output)
    assets = Path(__file__).parent/"web"
    plotly = get_plotlyjs().encode()

    class Handler(BaseHTTPRequestHandler):
        def send(self, status, data, kind="application/json"):
            body = json.dumps(data, allow_nan=False).encode() if kind == "application/json" else data
            self.send_response(status)
            self.send_header("Content-Type", kind)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            path = self.path.split("?", 1)[0]
            if path in ("/api/state", "/api/status"):
                self.send(200, editor.snapshot(full=path == "/api/state"))
            elif path == "/plotly.js":
                self.send(200, plotly, "application/javascript")
            elif path in ("/", "/app.js", "/style.css"):
                name = "index.html" if path == "/" else path[1:]
                kind = {"index.html": "text/html; charset=utf-8", "app.js": "application/javascript",
                        "style.css": "text/css"}[name]
                self.send(200, (assets/name).read_bytes(), kind)
            else:
                self.send(404, {"error": "Not found"})

        def do_POST(self):
            if self.path != "/api/solve":
                self.send(404, {"error": "Not found"})
                return
            origin = self.headers.get("Origin")
            if origin and origin not in (f"http://127.0.0.1:{port}", f"http://localhost:{port}"):
                self.send(403, {"error": "Local viewer requests only"})
                return
            try:
                length = int(self.headers.get("Content-Length", 0))
                if not 0 < length <= 128000 or self.headers.get("Content-Type") != "application/json":
                    raise ValueError("Expected a small application/json request")
                body = json.loads(self.rfile.read(length))
                editor.start(body["overrides"], body.get("duration_s"))
                self.send(202, editor.snapshot())
            except RuntimeError as error:
                self.send(409, {"error": str(error)})
            except (ValueError, KeyError, TypeError) as error:
                self.send(400, {"error": str(error)})

        def log_message(self, format, *args):
            if not self.path.startswith("/api/status"):
                super().log_message(format, *args)

    server = ThreadingHTTPServer(("127.0.0.1", port), Handler)
    editor.start(editor.overrides)
    print(f"Safe Skies editor: http://127.0.0.1:{port} (Ctrl+C to stop)", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
