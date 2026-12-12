"""Build publication figures from a verified run and documented historical measurements.

Run solve_coordinated.py and compare_easy_methods.py --skip-gradient first, or point
--run/--methods at existing run directories. Generated PDF figures are kept with the
LaTeX report so it can compile without rerunning optimization.
"""

import argparse
import json
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.collections import PatchCollection
from matplotlib.patches import FancyArrowPatch, FancyBboxPatch, Polygon

from safe_skies.visualization import continuous_positions

COLORS = ("#2166c5", "#d44960", "#14856f")
ROOT = Path(__file__).resolve().parents[1]


def read_json(path):
    return json.loads(path.read_text())


def save(fig, output, name):
    fig.savefig(output / f"{name}.pdf", bbox_inches="tight")
    plt.close(fig)


def historical_sweeps():
    """Read the retained historical table, rather than embedding a second set of values."""
    lines = (ROOT / "PROJECT_REPORT.md").read_text().splitlines()
    rows = {}
    for line in lines:
        if not line.startswith("| `"):
            continue
        fields = [field.strip().strip("`") for field in line.strip("|").split("|")]
        if len(fields) == 9:
            rows[fields[0]] = fields
    return rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run", type=Path, default=ROOT / "outputs/coordinated/dla5-urban-n3")
    parser.add_argument("--methods", type=Path, default=ROOT / "outputs/methods/dla5-urban-n3")
    parser.add_argument("--output", type=Path, default=ROOT / "report/figures")
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    plt.rcParams.update({"font.size": 9, "axes.spines.top": False,
                         "axes.spines.right": False, "axes.titleweight": "semibold",
                         "pdf.fonttype": 42, "figure.dpi": 150})
    scenario = read_json(args.run / "instance.json")
    buildings = read_json(args.run / "buildings.local.json")
    verification = read_json(args.run / "verification.json")
    history = read_json(args.run / "scp_history.json")["iterations"]
    cfg, dt = scenario["config"], scenario["dt_s"]
    with np.load(args.run / "trajectories.npz") as arrays:
        trajectories = {
            mode: {"time_s": arrays["time_s"], **{
                key: arrays[f"{mode}_{key}"] for key in
                ("position_m", "velocity_m_s", "acceleration_m_s2")}}
            for mode in ("independent", "independent_same_timing", "coordinated")}
    time = np.linspace(0, cfg["duration_s"], 2401)
    positions = {mode: continuous_positions(traj, dt, time)
                 for mode, traj in trajectories.items()}

    fig, ax = plt.subplots(figsize=(10.2, 2.7), layout="constrained")
    ax.axis("off")
    stages = [("Real inputs", "Amazon stops\nOSM footprints"),
              ("Preprocessing", "Local metres\nPads + convex cells"),
              ("Independent QPs", "Minimum effort\nReference + Newton"),
              ("Coordination", "SCP + refinement\nSchedule search"),
              ("Verification", "Continuous checks\nCost comparison")]
    for i, (title, detail) in enumerate(stages):
        x = 0.01 + i * 0.2
        ax.add_patch(FancyBboxPatch((x, 0.25), 0.175, 0.5, boxstyle="round,pad=0.008",
                                   transform=ax.transAxes, fc="#edf4fa", ec="#b7ccdf"))
        ax.text(x + 0.0875, 0.61, title, ha="center", weight="bold", transform=ax.transAxes)
        ax.text(x + 0.0875, 0.43, detail, ha="center", va="center", transform=ax.transAxes)
        if i < 4:
            ax.add_patch(FancyArrowPatch((x + 0.177, 0.5), (x + 0.198, 0.5),
                                        transform=ax.transAxes, arrowstyle="-|>",
                                        mutation_scale=12, color="#496a86"))
    save(fig, args.output, "pipeline")

    fig, axes = plt.subplots(1, 2, figsize=(9.7, 3.3), layout="constrained")
    axes[0].barh(["Training", "Evaluation"], [6112, 3052], color=[COLORS[0], COLORS[2]])
    for y, count in enumerate((6112, 3052)):
        axes[0].text(count + 100, y, f"{count:,}", va="center")
    axes[0].set(xlabel="Routes in local archive", xlim=(0, 7200),
                title="9,164 local Amazon routes")
    counts = [sum(f["properties"]["height_source"] == source for f in buildings["features"])
              for source in ("height_tag", "levels_assumption", "unknown")]
    axes[1].bar(["Explicit tag", "Levels x 3 m", "Unknown"], counts,
                color=[COLORS[0], COLORS[2], "#d49a43"])
    for x, count in enumerate(counts):
        axes[1].text(x, count + 18, str(count), ha="center")
    axes[1].set(ylabel="Building footprints", ylim=(0, 850), title="1,510 OSM footprints")
    save(fig, args.output, "dataset-coverage")

    fig, axes = plt.subplots(1, 2, figsize=(10, 4.6), layout="constrained")
    patches, facecolors = [], []
    for feature in buildings["features"]:
        geometry = feature["geometry"]
        polygons = geometry["coordinates"] if geometry["type"] == "MultiPolygon" else [geometry["coordinates"]]
        for polygon in polygons:
            patches.append(Polygon(polygon[0]))
            facecolors.append("#e5bf83" if feature["properties"]["height_assumed"] else "#c8d2db")
    for ax in axes:
        ax.add_collection(PatchCollection(patches, facecolors=facecolors,
                                         edgecolors="white", linewidths=0.15, rasterized=True))
        for drone, color in enumerate(COLORS):
            original, coordinated = positions["independent"][drone], positions["coordinated"][drone]
            ax.plot(original[:, 0], original[:, 1], "--", color=color, lw=0.9, alpha=0.6)
            ax.plot(coordinated[:, 0], coordinated[:, 1], color=color, lw=1.3,
                    label=f"Drone {drone + 1}")
            ax.scatter(*coordinated[0, :2], marker="s", color=color, s=18)
            ax.scatter(*coordinated[-1, :2], marker="^", color=color, s=22)
        ax.set(xlabel="Local east (m)", ylabel="Local north (m)", aspect="equal")
    axes[0].autoscale_view()
    axes[0].set_title("Full routes: solid coordinated, dashed independent")
    axes[0].legend(loc="lower left", fontsize=8)
    starts = np.asarray(scenario["starts_m"])
    center = starts.mean(axis=0)
    axes[1].set(xlim=(center[0] - 100, center[0] + 110),
                ylim=(center[1] - 35, center[1] + 175), title="Shared depot area")
    fig.supxlabel("© OpenStreetMap contributors (ODbL) · orange: assumed heights · squares: starts · triangles: goals", fontsize=8)
    save(fig, args.output, "routes-and-buildings")

    fig, axes = plt.subplots(1, 3, figsize=(10.2, 3.3), sharey=True, layout="constrained")
    for ax, (i, j) in zip(axes, ((0, 1), (0, 2), (1, 2)), strict=True):
        for mode, style, color, label in (
                ("independent", "--", "#8a8f98", "Original independent"),
                ("independent_same_timing", ":", "#c58728", "Same-timing independent"),
                ("coordinated", "-", COLORS[0], "Coordinated SCP")):
            distance = np.linalg.norm(positions[mode][i] - positions[mode][j], axis=1)
            ax.plot(time, distance, style, color=color, lw=1.5, label=label)
        ax.axhline(cfg["separation_m"], color="#b53b3b", lw=1, label="10 m requirement")
        for mode, marker, color in (("independent", "x", "#777777"),
                                    ("coordinated", "o", COLORS[0])):
            pair = next(p for p in verification[mode]["pairwise_minima"] if p["drones"] == [i, j])
            ax.plot(pair["time_s"], pair["minimum_distance_m"], marker, color=color, ms=4)
        ax.set(xlim=(0, 60), ylim=(0, 40), xlabel="Time (s)", title=f"Drones {i + 1} and {j + 1}")
        ax.grid(alpha=0.2)
    axes[0].set_ylabel("Pairwise distance (m)")
    axes[1].legend(fontsize=6.5, loc="upper right")
    save(fig, args.output, "continuous-separation")

    traj = trajectories["coordinated"]
    fig, axes = plt.subplots(1, 3, figsize=(10.2, 3), layout="constrained")
    for drone, color in enumerate(COLORS):
        axes[0].plot(traj["time_s"], traj["position_m"][drone, :, 2], color=color,
                     label=f"Drone {drone + 1}")
        axes[1].plot(traj["time_s"], np.abs(traj["velocity_m_s"][drone]).max(axis=1), color=color)
        axes[2].step(traj["time_s"][:-1], np.abs(traj["acceleration_m_s2"][drone]).max(axis=1),
                     color=color, where="post")
    for ax, title, ylabel in zip(axes, ("Altitude", "Maximum velocity component", "Maximum acceleration component"),
                                 ("Altitude (m)", "Speed component (m/s)", "Acceleration component (m/s²)"), strict=True):
        ax.set(title=title, xlabel="Time (s)", ylabel=ylabel)
        ax.grid(alpha=0.2)
    axes[1].axhline(cfg["velocity_component_limit_m_s"], color="#b53b3b", ls="--", lw=1)
    axes[2].axhline(cfg["acceleration_component_limit_m_s2"], color="#b53b3b", ls="--", lw=1)
    axes[0].legend(fontsize=8)
    save(fig, args.output, "motion-diagnostics")

    rows = [row for row in history if "effort" in row]
    it = [row["iteration"] + 1 for row in rows]
    fig, axes = plt.subplots(1, 3, figsize=(10.2, 3), layout="constrained")
    for ax, key, title, ylabel in (
            (axes[0], "effort", "Control effort", "J (m²/s³)"),
            (axes[1], "min_continuous_separation_m", "Continuous minimum distance", "Distance (m)"),
            (axes[2], "samples", "Active separation samples", "Number of sample cuts")):
        ax.plot(it, [row[key] for row in rows], "o-", color=COLORS[0], ms=4)
        ax.set(title=title, xlabel="SCP iteration", ylabel=ylabel, xticks=it)
        ax.ticklabel_format(axis="y", useOffset=False)
        ax.grid(alpha=0.2)
    axes[1].axhline(cfg["separation_m"], color="#b53b3b", ls="--", lw=1)
    save(fig, args.output, "scp-convergence")

    comparison = read_json(args.methods / "comparison.json")
    with np.load(args.methods / "traces.npz") as traces:
        fig, ax = plt.subplots(figsize=(8.8, 3.4), layout="constrained")
        reference = comparison["rows"][0]["objective"]
        # Per-drone reference values are stored in the verified independent run.
        objectives = read_json(args.run / "metrics.json")["independent_solver_records"]
        for drone, color in enumerate(COLORS, 1):
            exact = objectives[drone - 1]["objective"]
            gap = np.maximum((traces[f"newton_drone{drone}_objective"] - exact) / exact, 1e-12)
            ax.semilogy(traces[f"newton_drone{drone}_iteration"], gap, color=color,
                        label=f"Drone {drone}", lw=1.4)
        ax.set(xlabel="Cumulative Newton steps", ylabel="Relative effort gap to Clarabel",
               title=f"Real-scenario barrier Newton: total reference J = {reference:.6f}")
        ax.grid(alpha=0.2, which="both")
        ax.legend()
        save(fig, args.output, "newton-convergence")

    historical = historical_sweeps()
    fig, axes = plt.subplots(1, 3, figsize=(10.2, 3.2), layout="constrained")
    distances = (5, 10, 15, 20)
    rows = [historical[f"dsafe-{d}-pads20"] for d in distances]
    axes[0].plot(distances, [float(r[7]) for r in rows], "o-", color=COLORS[0])
    axes[0].set(xlabel="Required separation (m)", ylabel="Price of realism (%)",
                title="Separation: pads fixed at 20 m")
    rows = [historical[name] for name in ("n3", "horizon-270", "horizon-300")]
    for col, style, color, label in ((5, "s--", "#8a8f98", "Same-timing independent"),
                                     (6, "o-", COLORS[0], "Coordinated")):
        axes[1].plot([float(r[3]) for r in rows], [float(r[col]) for r in rows], style,
                     color=color, label=label)
    axes[1].set(xlabel="Horizon (s)", ylabel="Control effort J (m²/s³)", title="Time versus effort")
    axes[1].legend(fontsize=6.5)
    rows = [historical[name] for name in ("n2", "n3", "n5")]
    axes[2].bar([f"N={r[1]}" for r in rows], [float(r[7]) for r in rows], color=COLORS[0])
    for x, row in enumerate(rows):
        axes[2].text(x, float(row[7]) + 0.06, f"{float(row[7]):.3f}%", ha="center", fontsize=8)
    axes[2].set(ylabel="Price of realism (%)", ylim=(0, 3.1), title="Fleet size")
    for ax in axes:
        ax.grid(axis="y", alpha=0.2)
    save(fig, args.output, "historical-sweeps")
    print(f"Built {len(list(args.output.glob('*.pdf')))} report figures in {args.output}")


if __name__ == "__main__":
    main()
