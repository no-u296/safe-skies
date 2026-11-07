"""Reproducible corridor experiments shared by CLI and the local editing viewer."""

import hashlib
import importlib.metadata
import json
import time
from pathlib import Path

import numpy as np

from safe_skies.planning import prepare_corridor_scenario
from safe_skies.solvers import solve_independent
from safe_skies.verification import verify


def write_json(path, value):
    path.write_text(json.dumps(value, indent=2, allow_nan=False)+"\n")


def load_inputs(config_path):
    config = json.loads(Path(config_path).read_text())
    directory = Path("data/processed")/config["instance_id"]
    instance = json.loads((directory/"instance.json").read_text())
    summary = json.loads((directory/"summary.json").read_text())
    if not summary["covers_proposed_instance"] or summary["source_sha256"] != instance["osm_source_sha256"]:
        raise ValueError("Matching building cache and source provenance required")
    buildings = json.loads((directory/"buildings.local.json").read_text())
    return instance, buildings, config


def run_corridor_experiment(instance, buildings, config, overrides, output):
    output = Path(output)
    output.mkdir(parents=True, exist_ok=True)
    for name in ("trajectories.npz", "verification.json", "metrics.json", "instance.json",
                 "buildings.local.json", "corridors.json", "diagnostics.png"):
        (output/name).unlink(missing_ok=True)
    started = time.perf_counter()
    metrics = {"schema_version": 2, "status": "planning", "formulation": "independent_cell_chain_QP",
               "height_overrides_m": overrides, "config": config,
               "input_geometry_sha256": hashlib.sha256(json.dumps(buildings, sort_keys=True).encode()).hexdigest(),
               "software_versions": {p: importlib.metadata.version(p)
                                     for p in ("numpy", "cvxpy", "clarabel", "shapely", "plotly")}}
    write_json(output/"metrics.json", metrics)
    try:
        scenario, modeled, corridors = prepare_corridor_scenario(instance, buildings, config, overrides)
        for name, value in (("instance.json", scenario), ("buildings.local.json", modeled),
                            ("corridors.json", corridors)):
            write_json(output/name, value)
        trajectory, records = solve_independent(scenario, corridors)
        metrics["solver_records"] = records
        if trajectory is None:
            raise ValueError("QP solve failed/infeasible. Increase duration/intervals or review height edits.")
        report = verify(scenario, corridors, modeled, trajectory)
        np.savez_compressed(output/"trajectories.npz", **trajectory)
        write_json(output/"verification.json", report)
        metrics.update(status="verified_independent" if report["independent_feasible"] else "verification_failed",
                       objective=report["objective_recomputed"], joint_feasible=report["joint_feasible"],
                       wall_time_s=time.perf_counter()-started)
        write_json(output/"metrics.json", metrics)
        if not report["independent_feasible"]:
            raise ValueError("Independent verification failed; see verification.json")
        return {"scenario": scenario, "buildings": modeled, "corridors": corridors,
                "trajectory": {k: v.tolist() for k, v in trajectory.items()},
                "verification": report, "metrics": metrics}
    except Exception as error:
        metrics.update(status="failed", error=str(error), wall_time_s=time.perf_counter()-started)
        write_json(output/"metrics.json", metrics)
        (output/"trajectories.npz").unlink(missing_ok=True)
        raise
