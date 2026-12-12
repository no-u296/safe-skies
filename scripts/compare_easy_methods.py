"""Easy problem, three ways: CVXPY/Clarabel QP (reference), barrier + Newton, barrier + gradient.

All three solve the same per-drone convex QP (same dynamics, limits and fixed corridor
chains). The reference is the solver from `solvers.py`; the other two are the course
methods in `descent.py`. Every trajectory goes through the independent verifier, and the
iteration, time and objective-gap numbers are printed, saved and plotted.

    python scripts/compare_easy_methods.py              # main scenario, all 3 drones
    python scripts/compare_easy_methods.py --drones 1   # first drone only (faster)
    python scripts/compare_easy_methods.py --synthetic  # small self-contained case, seconds

Plain gradient descent is slow on the barrier problem (it is badly conditioned). It runs
under an explicit iteration budget (`--gradient-iterations` per barrier stage) and is
reported as `iteration_limit` with its objective gap if the budget runs out.
"""

import argparse
import copy
import json
import time
from pathlib import Path

import numpy as np

from safe_skies.descent import solve_easy_barrier
from safe_skies.solvers import solve_independent
from safe_skies.verification import kkt_certificate, verify

LABELS = {"qp": "QP (Clarabel)", "newton": "Barrier + Newton", "gradient": "Barrier + gradient descent"}
COLORS = {"newton": "#2a6fdb", "gradient": "#d1495b"}


def synthetic_case():
    """A small 100 m flight with active acceleration, speed and altitude-band limits."""
    scenario = {"starts_m": [[0.0, 0.0, 30.0]], "goals_m": [[100.0, 5.0, 31.0]], "dt_s": 1.0,
                "config": {"intervals": 60, "solver": "CLARABEL",
                           "velocity_component_limit_m_s": 2.0,
                           "acceleration_component_limit_m_s2": 0.5,
                           "building_vertical_margin_m": 5.0, "separation_m": 1.0,
                           "verification_tolerance": 1e-5}}
    corridor = {"lower_m": [-50.0, -10.0, 29.0], "upper_m": [150.0, 10.0, 32.0]}
    buildings = {"features": [{"properties": {"modeled_height_m": 20.0}}]}
    return scenario, corridor, buildings, "synthetic"


def real_case(config_path, overrides_path, drones):
    from safe_skies.experiments import load_inputs
    from safe_skies.planning import prepare_corridor_scenario

    instance, buildings, config = load_inputs(config_path)
    overrides = json.loads(overrides_path.read_text()) if overrides_path else {}
    scenario, modeled, corridors = prepare_corridor_scenario(instance, buildings, config, overrides)
    if drones is not None:
        scenario, corridors = first_drones(scenario, corridors, drones)
    return scenario, corridors, modeled, config["instance_id"]


def first_drones(scenario, corridors, n):
    """Nested subset of the first n drones (same rule as the experiments)."""
    scenario, corridors = copy.deepcopy(scenario), copy.deepcopy(corridors)
    for key in ("starts_m", "goals_m", "start_pads", "landing_pads"):
        scenario[key] = scenario[key][:n]
    for key in ("drone_cells", "interval_cell_ids", "guide_paths_xy_m"):
        corridors[key] = corridors[key][:n]
    return scenario, corridors


def run(scenario, corridor, buildings, gradient_iterations, skip_gradient):
    started = time.perf_counter()
    qp_trajectory, qp_records = solve_independent(scenario, corridor)
    results = {"qp": {"records": qp_records, "wall_time_s": time.perf_counter()-started,
                      "trajectory": qp_trajectory}}
    if any(r["objective"] is None for r in qp_records):
        raise SystemExit("The reference QP failed; nothing to compare: "
                         + json.dumps([r["status"] for r in qp_records]))
    methods = [("newton", {})]
    if not skip_gradient:
        methods.append(("gradient", {"max_gradient_iterations": gradient_iterations}))
    for method, options in methods:
        started = time.perf_counter()
        trajectory, records = solve_easy_barrier(scenario, corridor, method, **options)
        entry = {"records": records, "wall_time_s": time.perf_counter()-started,
                 "trajectory": trajectory}
        if trajectory is not None:
            report = verify(scenario, corridor, buildings, trajectory)
            entry["independent_feasible"] = report["independent_feasible"]
        results[method] = entry
        print(f"  finished {LABELS[method]} in {entry['wall_time_s']:.1f} s", flush=True)
    for entry in results.values():  # solver-independent optimality certificate per drone
        if entry.get("trajectory") is not None:
            entry["kkt"] = [kkt_certificate(scenario, corridor, entry["trajectory"], d)
                            for d in range(len(scenario["starts_m"]))]
    return results


def summarize(results):
    reference = np.array([r["objective"] for r in results["qp"]["records"]])
    rows = [{"method": "qp", "label": LABELS["qp"], "objective": float(reference.sum()),
             "gap_pct": 0.0, "iterations": sum(r.get("iterations", 0) for r in
                                               results["qp"]["records"]),
             "wall_time_s": results["qp"]["wall_time_s"], "status": "optimal",
             "independent_feasible": None, **kkt_summary(results["qp"])}]
    for method in ("newton", "gradient"):
        if method not in results:
            continue
        records = results[method]["records"]
        if results[method]["trajectory"] is None:
            rows.append({"method": method, "label": LABELS[method], "status": "no_interior",
                         "error": records[-1].get("error")})
            continue
        objective = np.array([r["objective"] for r in records])
        rows.append({
            "method": method, "label": LABELS[method], "objective": float(objective.sum()),
            "gap_pct": float(100*(objective.sum()-reference.sum())/reference.sum()),
            "per_drone_gap_pct": (100*(objective-reference)/reference).tolist(),
            "iterations": int(sum(r["iterations"] for r in records)),
            "barrier_stages": [r["outer_stages"] for r in records],
            "wall_time_s": results[method]["wall_time_s"],
            "status": "optimal" if all(r["status"] == "optimal" for r in records)
            else "iteration_limit",
            "independent_feasible": results[method]["independent_feasible"],
            **kkt_summary(results[method])})
    return rows


def kkt_summary(entry):
    reports = entry.get("kkt") or []
    if not reports:
        return {}
    return {"kkt_certified": all(r["certified"] for r in reports),
            "kkt_stationarity_max": max(r["stationarity_relative"] for r in reports),
            "kkt_active_rows": [r["active_rows"] for r in reports]}


def kkt_text(row):
    if "kkt_certified" not in row:
        return "—"
    word = "certified" if row["kkt_certified"] else "fails"
    return f"{word} ({row['kkt_stationarity_max']:.1e})"


def print_table(rows, label):
    print(f"\nEasy problem, {label}: total control effort J (m²/s³)\n")
    print(f"{'method':28s}{'J':>12s}{'gap vs QP':>12s}{'iterations':>12s}{'time (s)':>10s}"
          f"  {'status':16s}{'verified':10s}KKT (stationarity)")
    for r in rows:
        if "objective" not in r:
            print(f"{r['label']:28s}{'—':>12s}{'—':>12s}{'—':>12s}{'—':>10s}  {r['status']}")
            continue
        verified = {None: "reference", True: "pass", False: "FAIL"}[r["independent_feasible"]]
        print(f"{r['label']:28s}{r['objective']:12.4f}{r['gap_pct']:11.4f}%{r['iterations']:12d}"
              f"{r['wall_time_s']:10.1f}  {r['status']:16s}{verified:10s}{kkt_text(r)}")


def write_markdown(path, rows, label, budget):
    """Measured results as a Markdown table, so docs quote generated numbers only."""
    lines = [f"# Easy-problem solver comparison: {label}", "",
             "Generated by `scripts/compare_easy_methods.py`; do not edit by hand.", "",
             f"Gradient-descent budget: {budget} iterations per barrier stage.", "",
             "| Method | J (m²/s³) | Gap vs QP | Iterations | Time (s) | Status | Verified | KKT certificate (max stationarity) |",
             "| --- | ---: | ---: | ---: | ---: | --- | --- | --- |"]
    for r in rows:
        if "objective" not in r:
            lines.append(f"| {r['label']} | — | — | — | — | {r['status']} | — | — |")
            continue
        verified = {None: "reference", True: "pass", False: "FAIL"}[r["independent_feasible"]]
        lines.append(f"| {r['label']} | {r['objective']:.4f} | {r['gap_pct']:.4f} % | "
                     f"{r['iterations']:,} | {r['wall_time_s']:.1f} | {r['status']} | {verified} | "
                     f"{kkt_text(r)} |")
    lines += ["", "`iteration_limit` means the iteration budget ran out; the trajectory is still",
              "strictly feasible and verified, but not claimed near-optimal.", "",
              "The KKT certificate (`verification.kkt_certificate`) checks primal and dual",
              "feasibility, complementary slackness and stationarity of the reduced QP with",
              "multipliers recovered by nonnegative least squares. For a convex QP these",
              "exact conditions are sufficient for global optimality. The numerical certificate requires",
              "relative stationarity at most 1e-4, primal violation at most 1e-6, the scaled",
              "acceleration equality check, and λᵀs at most 1e-5 · max(1, J). With nonzero",
              "stationarity residual, λᵀs alone is not a rigorous suboptimality bound.", ""]
    Path(path).write_text("\n".join(lines), encoding="utf-8")


def save_convergence(path, results, label):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    reference = [r["objective"] for r in results["qp"]["records"]]
    fig, axes = plt.subplots(1, 2, figsize=(12, 4.2))
    for method in ("newton", "gradient"):
        if method not in results or results[method]["trajectory"] is None:
            continue
        for drone, record in enumerate(results[method]["records"]):
            trace = record["trace"]
            gap = np.maximum((np.array(trace["objective"])-reference[drone])/reference[drone],
                             1e-12)
            axes[0].loglog(trace["iteration"], gap, color=COLORS[method], alpha=0.8,
                           linewidth=1.6, label=LABELS[method] if drone == 0 else None)
            stages = np.array(trace["stage"])
            for stage in np.unique(stages)[:-1]:  # mark where the barrier weight t grows
                last = np.flatnonzero(stages == stage)[-1]
                axes[0].plot(trace["iteration"][last], gap[last], "|", color=COLORS[method],
                             markersize=9)
    axes[0].set(title="Objective gap to the QP optimum", xlabel="Cumulative iterations",
                ylabel="(J − J_QP) / J_QP")
    axes[0].grid(alpha=0.25, which="both")
    axes[0].legend(frameon=False)
    names = [m for m in ("newton", "gradient") if m in results]
    iterations = [sum(r["iterations"] for r in results[m]["records"]) for m in names]
    axes[1].bar([LABELS[m] for m in names], iterations, color=[COLORS[m] for m in names])
    axes[1].set_yscale("log")
    axes[1].set(title="Total iterations (all drones, log scale)", ylabel="Iterations")
    for x, value in enumerate(iterations):
        axes[1].annotate(f"{value:,}", (x, value), ha="center", va="bottom", fontsize=9)
    axes[1].grid(alpha=0.25, axis="y")
    fig.suptitle(f"Course methods vs the reference QP · {label} (ticks mark barrier stages)")
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--config", type=Path, default=Path("configs/dla5-urban.json"))
    parser.add_argument("--overrides", type=Path, help="JSON mapping unknown building IDs to metres")
    parser.add_argument("--drones", type=int, help="use only the first N drones")
    parser.add_argument("--synthetic", action="store_true", help="small self-contained case")
    parser.add_argument("--gradient-iterations", type=int, default=2000,
                        help="gradient-descent budget per barrier stage")
    parser.add_argument("--skip-gradient", action="store_true")
    parser.add_argument("--output", type=Path)
    parser.add_argument("--write-doc", type=Path, help="also write the results table as Markdown")
    args = parser.parse_args()
    if args.synthetic:
        scenario, corridor, buildings, name = synthetic_case()
    else:
        scenario, corridor, buildings, name = real_case(args.config, args.overrides, args.drones)
    output = args.output or Path("outputs/methods")/name
    output.mkdir(parents=True, exist_ok=True)
    n = len(scenario["starts_m"])
    print(f"Comparing easy-problem solvers on {name}: {n} drone(s), "
          f"{scenario['config']['intervals']} intervals", flush=True)
    results = run(scenario, corridor, buildings, args.gradient_iterations, args.skip_gradient)
    rows = summarize(results)
    label = f"{name} (N={n})"
    print_table(rows, label)
    summary = {"scenario": name, "drones": n, "intervals": scenario["config"]["intervals"],
               "gradient_iteration_budget_per_stage": args.gradient_iterations,
               "rows": rows,
               "barrier_records": {m: [{k: v for k, v in r.items() if k != "trace"}
                                       for r in results[m]["records"]]
                                   for m in ("newton", "gradient") if m in results},
               "kkt": {m: results[m].get("kkt") for m in results}}
    (output/"comparison.json").write_text(json.dumps(summary, indent=2, allow_nan=False)+"\n")
    arrays = {f"{m}_drone{d+1}_{key}": np.array(r["trace"][key])
              for m in ("newton", "gradient") if m in results
              and results[m]["trajectory"] is not None
              for d, r in enumerate(results[m]["records"])
              for key in ("iteration", "objective", "t", "stage")}
    np.savez_compressed(output/"traces.npz", **arrays)
    save_convergence(output/"convergence.png", results, label)
    if args.write_doc:
        write_markdown(args.write_doc, rows, label, args.gradient_iterations)
        print(f"Results table: {args.write_doc}")
    print(f"\nOutputs: {output}/ (comparison.json, traces.npz, convergence.png)")


if __name__ == "__main__":
    main()
