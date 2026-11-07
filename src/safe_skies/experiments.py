"""Reproducible corridor experiments shared by CLI and the local editing viewer."""

import hashlib
import importlib.metadata
import json
import time
from pathlib import Path

import numpy as np

from safe_skies.planning import prepare_corridor_scenario
from safe_skies.scp import coordinate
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


def price_of_realism(coordinated, independent):
    """(J_hard - sum J_easy) / sum J_easy * 100, guarded against tiny denominators."""
    if independent is None or coordinated is None or abs(independent) < 1e-9:
        return None
    return 100*(coordinated-independent)/independent


def run_coordinated_experiment(instance, buildings, config, overrides, output):
    """Independent baseline, coordinated SCP (with launch re-timing if needed), verification.

    Saved files: instance/buildings/corridors (the corridors actually used by the
    coordinated solve), corridors-original.json, trajectories.npz with `independent_*`
    (original timing), `independent_same_timing_*` and `coordinated_*` arrays,
    verification.json (all three reports), scp_history.json and metrics.json.
    """
    output = Path(output)
    output.mkdir(parents=True, exist_ok=True)
    names = ("trajectories.npz", "verification.json", "metrics.json", "instance.json",
             "buildings.local.json", "corridors.json", "corridors-original.json",
             "scp_history.json", "diagnostics.png", "overview.png", "scp_convergence.png",
             "separation.png")
    for name in names:
        (output/name).unlink(missing_ok=True)
    started = time.perf_counter()
    metrics = {"schema_version": 3, "status": "planning", "formulation": "coordinated_cell_chain_SCP",
               "height_overrides_m": overrides, "config": config,
               "input_geometry_sha256": hashlib.sha256(json.dumps(buildings, sort_keys=True).encode()).hexdigest(),
               "software_versions": {p: importlib.metadata.version(p)
                                     for p in ("numpy", "cvxpy", "clarabel", "shapely", "plotly")}}
    write_json(output/"metrics.json", metrics)
    try:
        scenario, modeled, corridors = prepare_corridor_scenario(instance, buildings, config, overrides)
        write_json(output/"instance.json", scenario)
        write_json(output/"buildings.local.json", modeled)
        write_json(output/"corridors-original.json", corridors)
        baseline, records = solve_independent(scenario, corridors)
        metrics["independent_solver_records"] = records
        if baseline is None:
            raise ValueError("Independent QP failed/infeasible; no baseline to coordinate.")
        baseline_report = verify(scenario, corridors, modeled, baseline)
        result = coordinate(scenario, corridors)
        metrics["coordination_candidates"] = result["candidates"]
        if "trajectory" not in result:
            raise ValueError("Coordinated solve produced no candidate trajectory.")
        used = result["corridor"]
        write_json(output/"corridors.json", used)
        same_report = verify(scenario, used, modeled, result["baseline"])
        coordinated_report = verify(scenario, used, modeled, result["trajectory"])
        arrays = {"time_s": baseline["time_s"]}
        for prefix, trajectory in (("independent", baseline),
                                   ("independent_same_timing", result["baseline"]),
                                   ("coordinated", result["trajectory"])):
            for key in ("position_m", "velocity_m_s", "acceleration_m_s2"):
                arrays[f"{prefix}_{key}"] = trajectory[key]
        np.savez_compressed(output/"trajectories.npz", **arrays)
        write_json(output/"verification.json", {"independent": baseline_report,
                                                "independent_same_timing": same_report,
                                                "coordinated": coordinated_report})
        write_json(output/"scp_history.json", {"summary": result["summary"],
                                               "selected": result["label"],
                                               "iterations": result["history"]})
        verified = (coordinated_report["joint_feasible"] and same_report["independent_feasible"]
                    and baseline_report["independent_feasible"])
        j_coord = coordinated_report["objective_recomputed"]
        j_same = same_report["objective_recomputed"]
        j_base = baseline_report["objective_recomputed"]
        metrics.update(
            status="verified_coordinated" if verified else "coordination_failed",
            joint_feasible=coordinated_report["joint_feasible"],
            selected_timing=result["label"],
            launch_delay_s=[d*scenario["dt_s"] for d in used.get(
                "launch_delay_intervals", [0]*len(scenario["starts_m"]))],
            objective_independent=j_base, objective_independent_same_timing=j_same,
            objective_coordinated=j_coord,
            price_of_realism_pct=price_of_realism(j_coord, j_same) if verified else None,
            price_of_realism_vs_original_timing_pct=(price_of_realism(j_coord, j_base)
                                                     if verified else None),
            scp_summary=result["summary"], wall_time_s=time.perf_counter()-started)
        if verified and metrics["price_of_realism_pct"] < -1e-6:
            metrics["warning"] = ("Negative price of realism against the same-timing baseline: "
                                  "investigate solver tolerances or a non-optimal baseline.")
        write_json(output/"metrics.json", metrics)
        if not verified:
            raise ValueError("Coordinated trajectory failed verification; see verification.json")
        return {"scenario": scenario, "buildings": modeled, "corridors": used,
                "baseline": baseline, "result": result, "metrics": metrics,
                "verification": {"independent": baseline_report,
                                 "independent_same_timing": same_report,
                                 "coordinated": coordinated_report}}
    except Exception as error:
        metrics.update(status="failed", error=str(error), wall_time_s=time.perf_counter()-started)
        write_json(output/"metrics.json", metrics)
        (output/"trajectories.npz").unlink(missing_ok=True)
        raise
