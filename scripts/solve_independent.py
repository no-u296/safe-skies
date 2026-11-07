"""Build the configured overhead scenario, solve, independently verify and export."""

import argparse
import hashlib
import importlib.metadata
import json
from pathlib import Path

import numpy as np

from safe_skies.experiments import price_of_realism
from safe_skies.overhead import prepare_scenario
from safe_skies.scp import solve_scp
from safe_skies.solvers import solve_independent
from safe_skies.verification import verify
from safe_skies.visualization import save_diagnostics, save_trajectory_preview


def write_json(path, value):
    path.write_text(json.dumps(value, indent=2, allow_nan=False)+"\n")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=Path("configs/dla5-overhead.json"))
    parser.add_argument("--output", type=Path, default=Path("outputs/independent/dla5-overhead"))
    parser.add_argument("--coordinate", action="store_true",
                        help="Also run coordinated SCP and save coordinated_* results")
    args = parser.parse_args()
    config = json.loads(args.config.read_text())
    source = Path("data/processed")/config["instance_id"]
    instance = json.loads((source/"instance.json").read_text())
    summary = json.loads((source/"summary.json").read_text())
    if not summary["covers_proposed_instance"]:
        raise ValueError("Matching-area building coverage required")
    if summary["source_sha256"] != instance["osm_source_sha256"]:
        raise ValueError("Instance/building provenance mismatch")
    buildings = json.loads((source/"buildings.local.json").read_text())
    scenario, modeled, corridor = prepare_scenario(instance, buildings, config)
    # Hash the actual derived geometry as well as preserving source provenance.
    scenario["building_geometry_sha256"] = hashlib.sha256(
        (source/"buildings.local.json").read_bytes()).hexdigest()
    output = args.output
    output.mkdir(parents=True, exist_ok=True)
    # Remove stale success artifacts if this run fails or is infeasible.
    for name in ("trajectories.npz", "verification.json", "preview.html", "diagnostics.png",
                 "metrics.json", "coordinated.npz", "coordinated-verification.json",
                 "scp_history.json"):
        (output/name).unlink(missing_ok=True)
    write_json(output/"instance.json", scenario)
    write_json(output/"buildings.local.json", modeled)
    write_json(output/"corridors.json", corridor)
    trajectory, records = solve_independent(scenario, corridor)
    metrics = {"schema_version": 1, "formulation": "independent_box_QP",
               "config_sha256": hashlib.sha256(json.dumps(config, sort_keys=True).encode()).hexdigest(),
               "software_versions": {p: importlib.metadata.version(p)
                                     for p in ("numpy", "cvxpy", "clarabel", "osqp", "shapely", "plotly")},
               "solver_records": records, "status": "solver_failed"}
    write_json(output/"metrics.json", metrics)
    if trajectory is None:
        raise SystemExit("Independent solve failed; inspect metrics.json")
    np.savez_compressed(output/"trajectories.npz", **trajectory)
    report = verify(scenario, corridor, modeled, trajectory)
    write_json(output/"verification.json", report)
    metrics.update({"status": "verified_independent" if report["independent_feasible"]
                    else "verification_failed", "objective": report["objective_recomputed"],
                    "joint_feasible": report["joint_feasible"]})
    write_json(output/"metrics.json", metrics)
    save_trajectory_preview(output/"preview.html", scenario, modeled, trajectory, report)
    save_diagnostics(output/"diagnostics.png", scenario, trajectory, report)
    print(json.dumps(metrics, indent=2))
    print("Continuous pairwise minima:", report["pairwise_minima"])
    print("Preview:", output/"preview.html")
    if not report["independent_feasible"]:
        raise SystemExit("Independent verification failed")
    if args.coordinate:
        coordinated, history, scp_summary = solve_scp(scenario, corridor, trajectory)
        joint = verify(scenario, corridor, modeled, coordinated)
        write_json(output/"scp_history.json", {"summary": scp_summary, "iterations": history})
        write_json(output/"coordinated-verification.json", joint)
        np.savez_compressed(output/"coordinated.npz", **coordinated)
        ok = joint["joint_feasible"]
        metrics.update(coordinated_status="verified_coordinated" if ok else "coordination_failed",
                       objective_coordinated=joint["objective_recomputed"],
                       price_of_realism_pct=price_of_realism(joint["objective_recomputed"],
                                                             report["objective_recomputed"])
                       if ok else None)
        write_json(output/"metrics.json", metrics)
        print("Coordinated:", metrics["coordinated_status"], "J =", metrics["objective_coordinated"],
              "price of realism % =", metrics["price_of_realism_pct"])
        print("Coordinated minima:", [round(p["minimum_distance_m"], 4)
                                      for p in joint["pairwise_minima"]])
        if not ok:
            raise SystemExit("Coordinated verification failed")


if __name__ == "__main__":
    main()
