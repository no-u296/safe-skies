"""Hard-problem experiments: fleet size, separation distance and horizon sweeps.

Each case runs the full coordinated pipeline (independent baseline, SCP with launch
re-timing, independent verification) on the real DLA5 data and records the price of
realism. N=2 uses the first two stops of the main instance (nested stop sets).

`--include-n5` adds the five-drone case on `dla5-urban-n5` (build it first with
`python scripts/prepare_corridor_instance.py --n 5`). Its first three stops are the main
instance's stops. Failures are recorded in the summary rather than hidden.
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
    # D_safe sweep with pads fixed 20 m apart, so only the separation requirement changes.
    for d in (5.0, 10.0, 15.0, 20.0):
        yield f"dsafe-{d:g}-pads20", 3, {"separation_m": d, "pad_spacing_m": 20.0}
    # Free altitude (one wide shared band with the main band's 8 m floor, so the same guide
    # paths, and the main band's interval allocation) vs fixed altitude lanes separated by
    # more than D_safe.
    yield "free-altitude-8-30", 3, {"transit_altitude_m": 19.0, "transit_half_band_m": 11.0,
                                    "allocation_ceiling_m": 12.0}
    yield "lanes-10-24-38", 3, {"transit_altitudes_m": [10.0, 24.0, 38.0]}
    # Robustness to the 191 unknown building heights (main run uses 20 m). Any unknown height
    # at or above the transit floor minus the vertical margin (8 - 2 = 6 m) blocks the same way.
    for height in (4.0, 10.0, 30.0):
        yield f"unknown-height-{height:g}", 3, {"unknown_height_m": height}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=Path("configs/dla5-urban.json"))
    parser.add_argument("--output", type=Path, default=Path("outputs/experiments"))
    parser.add_argument("--include-n5", action="store_true", help="also run the N=5 case")
    parser.add_argument("--n5-config", type=Path, default=Path("configs/dla5-urban-n5.json"))
    parser.add_argument("--only", help="comma-separated case names to (re)run; their rows replace "
                                       "the same cases in an existing summary.json")
    args = parser.parse_args()
    instance, buildings, config = load_inputs(args.config)
    jobs = [(name, n, changes, instance, buildings, config)
            for name, n, changes in cases(config)]
    if args.include_n5:
        n5_instance, n5_buildings, n5_config = load_inputs(args.n5_config)
        jobs.append(("n5", 5, {}, n5_instance, n5_buildings, n5_config))
    if args.only:
        wanted = set(args.only.split(","))
        unknown = wanted-{job[0] for job in jobs}
        if unknown:
            parser.error(f"unknown case(s): {', '.join(sorted(unknown))}")
        jobs = [job for job in jobs if job[0] in wanted]
    rows = []
    for name, n, changes, base_instance, base_buildings, base_config in jobs:
        case_instance = copy.deepcopy(base_instance)
        case_instance["stops"] = case_instance["stops"][:n]
        case_config = {**copy.deepcopy(base_config), **changes}
        print(f"== {name}: N={n} {changes}", flush=True)
        row = {"case": name, "drones": n, "separation_m": case_config["separation_m"],
               "duration_s": case_config["duration_s"]}
        try:
            run = run_coordinated_experiment(case_instance, base_buildings, case_config, {},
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
    if args.only and (args.output/"summary.json").exists():
        previous = json.loads((args.output/"summary.json").read_text())
        order = [name for name, *_ in cases(config)]+["n5"]
        merged = {row["case"]: row for row in previous}
        merged.update({row["case"]: row for row in rows})
        rows = sorted(merged.values(), key=lambda r: order.index(r["case"])
                      if r["case"] in order else len(order))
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

    ok = {r["case"]: r for r in rows if r.get("status") == "verified_coordinated"}
    fig, axes = plt.subplots(1, 3, figsize=(16, 3.8))
    # Price of realism vs D_safe: pads moving with D (old sweep) and pads fixed 20 m apart.
    for names, style, label in (
            (["dsafe-5", "n3", "dsafe-15", "dsafe-20"], dict(color="#8a8f98", linestyle="--",
                                                          marker="s"), "pads spaced D apart"),
            ([f"dsafe-{d}-pads20" for d in (5, 10, 15, 20)], dict(color="#2a6fdb", marker="o"),
             "pads fixed 20 m apart")):
        series = [ok[n] for n in names if n in ok]
        axes[0].plot([r["separation_m"] for r in series],
                     [r["price_of_realism_pct"] for r in series], linewidth=2, markersize=7,
                     label=label, **style)
    axes[0].set(title="Price of realism vs required separation (N=3, 240 s)",
                xlabel="D_safe (m)", ylabel="Price of realism (%)")
    axes[0].legend(frameon=False)
    horizon = [ok[n] for n in ("n3", "horizon-270", "horizon-300") if n in ok]
    axes[1].plot([r["duration_s"] for r in horizon], [r["J_independent_same_timing"] for r in horizon],
                 "s--", color="#8a8f98", linewidth=1.6, markersize=7, label="Independent (same timing)")
    axes[1].plot([r["duration_s"] for r in horizon], [r["J_coordinated"] for r in horizon],
                 "o-", color="#2a6fdb", linewidth=2, markersize=7, label="Coordinated (SCP)")
    axes[1].set(title="Delivery time vs control effort (N=3, D_safe=10 m)",
                xlabel="Horizon (s; 180 and 210 s infeasible)", ylabel="Total control effort J (m²/s³)")
    axes[1].legend(frameon=False)
    fleet = [ok[n] for n in ("n2", "n3", "n5") if n in ok]
    axes[2].bar([f"N={r['drones']}" for r in fleet], [r["price_of_realism_pct"] for r in fleet],
                color="#2a6fdb", width=0.5)
    for x, r in enumerate(fleet):
        axes[2].annotate(f"{r['price_of_realism_pct']:.3f} %", (x, r["price_of_realism_pct"]),
                         ha="center", va="bottom", fontsize=9)
    axes[2].margins(y=0.2)
    axes[2].set(title="Price of realism vs fleet size (D_safe=10 m, 240 s)",
                ylabel="Price of realism (%)")
    for ax in axes:
        ax.grid(alpha=0.25)
    fig.tight_layout()
    fig.savefig(output/"experiments.png", dpi=150)
    plt.close(fig)


if __name__ == "__main__":
    main()
