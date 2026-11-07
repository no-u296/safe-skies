"""Solve the larger takeoff/transit/landing scenario with fixed convex corridors."""

import argparse
import json
from pathlib import Path

import numpy as np

from safe_skies.experiments import load_inputs, run_corridor_experiment
from safe_skies.visualization import save_corridor_overview, save_diagnostics


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=Path("configs/dla5-urban.json"))
    parser.add_argument("--overrides", type=Path, help="JSON object mapping unknown building IDs to metres")
    parser.add_argument("--output", type=Path, default=Path("outputs/corridors/dla5-urban-n3"))
    args = parser.parse_args()
    inputs = load_inputs(args.config)
    overrides = json.loads(args.overrides.read_text()) if args.overrides else {}
    result = run_corridor_experiment(*inputs, overrides, args.output)
    trajectory = {k: np.array(v) for k, v in result["trajectory"].items()}
    save_diagnostics(args.output/"diagnostics.png", result["scenario"], trajectory, result["verification"])
    save_corridor_overview(args.output/"overview.png", result)
    print(json.dumps(result["metrics"], indent=2))
    print("Separation checks:", result["verification"]["pairwise_minima"])
    print("Start the editor with: .venv/bin/python scripts/viewer.py")


if __name__ == "__main__":
    main()
