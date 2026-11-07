"""Hard-problem experiments: fleet size, separation distance and horizon sweeps.

Each case runs the full coordinated pipeline (independent baseline, SCP with launch
re-timing, independent verification) on the real DLA5 data and records the price of
realism. N=2 uses the first two stops of the main instance (nested stop sets).
"""

import argparse
import copy
import csv
import json
from pathlib import Path

from safe_skies.experiments import load_inputs, run_coordinated_experiment, write_json


def cases(base_config):
    yield "n2", 2, {}
    yield "n3", 3, {}
    for d in (5.0, 15.0, 20.0):
        yield f"dsafe-{d:g}", 3, {"separation_m": d}
    for duration in (180, 210, 270, 300):
        yield f"horizon-{duration}", 3, {"duration_s": float(duration), "intervals": duration}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=Path("configs/dla5-urban.json"))
    parser.add_argument("--output", type=Path, default=Path("outputs/experiments"))
    args = parser.parse_args()
    instance, buildings, config = load_inputs(args.config)
    rows = []
    for name, n, changes in cases(config):
        case_instance = copy.deepcopy(instance)
        case_instance["stops"] = case_instance["stops"][:n]
        case_config = {**copy.deepcopy(config), **changes}
        print(f"== {name}: N={n} {changes}", flush=True)
        row = {"case": name, "drones": n, "separation_m": case_config["separation_m"],
               "duration_s": case_config["duration_s"]}
        try:
            run = run_coordinated_experiment(case_instance, buildings, case_config, {},
                                             args.output/name)
            m = run["metrics"]
            row.update(status=m["status"], selected_timing=m["selected_timing"],
                       J_independent=m["objective_independent"],
                       J_independent_same_timing=m["objective_independent_same_timing"],
                       J_coordinated=m["objective_coordinated"],
                       price_of_realism_pct=m["price_of_realism_pct"],
                       price_of_realism_vs_original_timing_pct=m[
                           "price_of_realism_vs_original_timing_pct"],
                       min_separation_m=min(p["minimum_distance_m"] for p in
                                            run["verification"]["coordinated"]["pairwise_minima"]),
                       independent_min_separation_m=min(
                           p["minimum_distance_m"] for p in
                           run["verification"]["independent"]["pairwise_minima"]),
                       wall_time_s=m["wall_time_s"])
        except Exception as error:  # record failures instead of hiding them
            row.update(status="failed", error=str(error))
        rows.append(row)
        print(json.dumps(row), flush=True)
    args.output.mkdir(parents=True, exist_ok=True)
    write_json(args.output/"summary.json", rows)
    fields = sorted({k for row in rows for k in row}, key=lambda k: list(rows[0]).index(k)
                    if k in rows[0] else 99)
    with (args.output/"summary.csv").open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)
    save_figures(rows, args.output)
    print(f"Summary: {args.output/'summary.csv'}")


def save_figures(rows, output):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    ok = [r for r in rows if r.get("status") == "verified_coordinated"]
    fig, axes = plt.subplots(1, 2, figsize=(11, 3.8))
    sep = sorted((r for r in ok if r["drones"] == 3 and r["duration_s"] == 240.0),
                 key=lambda r: r["separation_m"])
    axes[0].plot([r["separation_m"] for r in sep], [r["price_of_realism_pct"] for r in sep],
                 "o-", color="#2a6fdb", linewidth=2, markersize=7)
    for r in sep:
        axes[0].annotate(r["selected_timing"].replace("delay ", ""), (r["separation_m"],
                         r["price_of_realism_pct"]), textcoords="offset points", xytext=(6, 6),
                         fontsize=8, color="#555")
    axes[0].margins(x=0.12, y=0.15)
    axes[0].set(title="Price of realism vs required separation (N=3, 240 s)",
                xlabel="D_safe (m)", ylabel="Price of realism (%)")
    hor = sorted((r for r in ok if r["drones"] == 3 and r["separation_m"] == 10.0),
                 key=lambda r: r["duration_s"])
    axes[1].plot([r["duration_s"] for r in hor], [r["J_independent_same_timing"] for r in hor],
                 "s--", color="#8a8f98", linewidth=1.6, markersize=7, label="Independent (same timing)")
    axes[1].plot([r["duration_s"] for r in hor], [r["J_coordinated"] for r in hor],
                 "o-", color="#2a6fdb", linewidth=2, markersize=7, label="Coordinated (SCP)")
    axes[1].set(title="Delivery time vs control effort (N=3, D_safe=10 m)",
                xlabel="Horizon (s)", ylabel="Total control effort J (m²/s³)")
    axes[1].legend(frameon=False)
    for ax in axes:
        ax.grid(alpha=0.25)
    fig.tight_layout()
    fig.savefig(output/"experiments.png", dpi=150)
    plt.close(fig)


if __name__ == "__main__":
    main()
