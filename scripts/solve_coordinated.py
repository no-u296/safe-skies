"""Solve the coordinated (hard) problem: independent baseline, SCP, verification, figures."""

import argparse
import json
from pathlib import Path

from safe_skies.experiments import load_inputs, run_coordinated_experiment
from safe_skies.visualization import (
    save_diagnostics,
    save_scp_convergence,
    save_separation_comparison,
)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=Path("configs/dla5-urban.json"))
    parser.add_argument("--overrides", type=Path, help="JSON object mapping unknown building IDs to metres")
    parser.add_argument("--output", type=Path, default=Path("outputs/coordinated/dla5-urban-n3"))
    args = parser.parse_args()
    inputs = load_inputs(args.config)
    overrides = json.loads(args.overrides.read_text()) if args.overrides else {}
    run = run_coordinated_experiment(*inputs, overrides, args.output)
    scenario, result = run["scenario"], run["result"]
    save_diagnostics(args.output/"diagnostics.png", scenario, result["trajectory"],
                     run["verification"]["coordinated"])
    save_separation_comparison(args.output/"separation.png", scenario, run["baseline"],
                               result["trajectory"], window_s=60)
    save_scp_convergence(args.output/"scp_convergence.png", result["history"],
                         scenario["config"]["separation_m"])
    m = run["metrics"]
    keys = ("status", "selected_timing", "launch_delay_s", "objective_independent",
            "objective_independent_same_timing", "objective_coordinated", "price_of_realism_pct",
            "price_of_realism_vs_original_timing_pct", "joint_feasible")
    print(json.dumps({k: m[k] for k in keys}, indent=2))
    print("Coordinated pairwise minima:",
          [(p["drones"], round(p["minimum_distance_m"], 4))
           for p in run["verification"]["coordinated"]["pairwise_minima"]])
    print(f"Outputs: {args.output}/")


if __name__ == "__main__":
    main()
