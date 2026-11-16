"""Newton, equality-constrained Newton and the barrier method on the easy problem.

Course-aligned analyses of `descent.py` on one drone of the main scenario (or a small
synthetic case), all generated rather than typed:

1. Newton convergence: the Newton decrement lambda^2/2 per iteration within each barrier
   stage (damped phase, then quadratic convergence), damped vs pure (full-step) Newton.
2. Equality-constrained Newton: the KKT-system route on the full accelerations against the
   null-space (reduced) route, plus an infeasible start.
3. Barrier method: the central path (J and the gap bound m/t against t), total Newton
   iterations against mu, Phase I on an infeasible horizon, and the barrier Hessian's
   condition number per stage.
4. First-order methods on the same barrier problem: gradient descent with Armijo or Wolfe
   line searches, and cyclic coordinate descent (synthetic case by default; they are slow).

    python scripts/newton_analysis.py --synthetic
    python scripts/newton_analysis.py                    # drone 1 of dla5-urban-n3
    python scripts/newton_analysis.py --write-doc docs/phase6-results.md
"""

import argparse
import copy
import json
import sys
import time
from pathlib import Path

import numpy as np

from safe_skies.descent import BarrierError, ReducedProblem, solve_barrier, solve_barrier_kkt

sys.path.insert(0, str(Path(__file__).parent))
from compare_easy_methods import real_case, synthetic_case  # noqa: E402

MUS = (2.0, 5.0, 10.0, 50.0, 100.0)


def strip(record):
    return {k: v for k, v in record.items() if k != "trace"}


def run(problem, first_order, first_order_budget):
    out = {}
    _, out["newton"] = solve_barrier(problem, "newton", record_condition=True)
    _, out["newton_pure"] = solve_barrier(problem, "newton", line_search="none")
    a, out["newton_kkt"] = solve_barrier_kkt(problem)
    _, out["newton_kkt_infeasible"] = solve_barrier_kkt(problem, infeasible_start=True)
    out["mu_sweep"] = []
    for mu in MUS:
        _, record = solve_barrier(problem, "newton", mu=mu)
        out["mu_sweep"].append({"mu": mu, "iterations": record["iterations"],
                                "stages": record["outer_stages"], "status": record["status"],
                                "objective": record["objective"],
                                "wall_time_s": record["wall_time_s"]})
    if first_order:
        for name, method, search in (("gradient_armijo", "gradient", "armijo"),
                                     ("gradient_wolfe", "gradient", "wolfe"),
                                     ("coordinate", "coordinate", "armijo")):
            _, out[name] = solve_barrier(problem, method, line_search=search,
                                         max_gradient_iterations=first_order_budget,
                                         record_condition=True)
    return out


def infeasible_horizon(scenario, corridor, duration):
    """Phase I on a horizon too short for the limits: must report no interior point."""
    short = copy.deepcopy(scenario)
    steps = int(duration)
    short["config"]["intervals"], short["dt_s"] = steps, duration/steps
    corridor = copy.deepcopy(corridor)
    if corridor.get("kind") == "fixed_convex_cell_chains":
        ids = np.array(corridor["interval_cell_ids"][0])
        counts = np.bincount(ids)
        scaled = np.maximum(1, np.floor(counts*steps/len(ids)).astype(int))
        scaled[np.argmax(scaled)] += steps-scaled.sum()
        corridor["interval_cell_ids"][0] = np.repeat(np.arange(len(counts)), scaled).tolist()
    try:
        ReducedProblem(short, corridor, 0).phase_one()
        return {"duration_s": duration, "result": "interior found"}
    except BarrierError as error:
        return {"duration_s": duration, "result": "no_interior", "message": str(error)}


def figures(out, path, label, reference):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(1, 3, figsize=(17, 4.4))
    trace = out["newton"]["trace"]
    stages = np.array(trace["stage"])
    for stage in np.unique(stages):
        index = np.flatnonzero(stages == stage)
        axes[0].semilogy(np.arange(1, len(index)+1), np.maximum(np.array(trace["decrement"])[index],
                         1e-16), "o-", markersize=3, linewidth=1.2, alpha=0.8,
                         label=f"stage {stage+1}" if stage in (0, stages.max()) else None)
    axes[0].set(title="Newton decrement λ²/2 within each barrier stage",
                xlabel="Newton iteration in the stage", ylabel="λ²/2 (log)")
    axes[0].legend(frameon=False, fontsize=8)
    path_rows = out["newton"]["central_path"]
    t = [r["t"] for r in path_rows]
    axes[1].loglog(t, [max(r["objective"]-reference, 1e-14) for r in path_rows], "o-",
                   color="#2a6fdb", linewidth=2, label="J(z*(t)) − J*")
    axes[1].loglog(t, [r["gap_bound"] for r in path_rows], "s--", color="#8a8f98",
                   linewidth=1.5, label="bound m/t")
    axes[1].set(title="Central path", xlabel="barrier weight t", ylabel="suboptimality")
    axes[1].legend(frameon=False)
    sweep = out["mu_sweep"]
    axes[2].semilogx([r["mu"] for r in sweep], [r["iterations"] for r in sweep], "o-",
                     color="#2a6fdb", linewidth=2)
    for r in sweep:
        axes[2].annotate(f"{r['stages']} stages", (r["mu"], r["iterations"]),
                         textcoords="offset points", xytext=(4, 6), fontsize=8, color="#555")
    axes[2].set(title="Total Newton iterations vs μ (t ← μ t)", xlabel="μ", ylabel="iterations")
    for ax in axes:
        ax.grid(alpha=0.25, which="both")
    fig.suptitle(f"Newton and the barrier method · {label}")
    fig.tight_layout()
    fig.savefig(path/"newton_barrier.png", dpi=150)
    plt.close(fig)
    names = [n for n in ("gradient_armijo", "gradient_wolfe", "coordinate") if n in out]
    if not names:
        return
    colors = {"newton": "#2a6fdb", "gradient_armijo": "#d1495b", "gradient_wolfe": "#e08e3c",
              "coordinate": "#14856f"}
    fig, axes = plt.subplots(1, 2, figsize=(12, 4.2))
    for name in ["newton", *names]:
        record = out[name]
        gap = np.maximum((np.array(record["trace"]["objective"])-reference)/reference, 1e-14)
        axes[0].loglog(record["trace"]["iteration"], gap, color=colors[name], linewidth=1.6,
                       label=f"{name.replace('_', ' ')} ({record['iterations']:,})")
    axes[0].set(title="Objective gap vs iterations (sweeps for coordinate descent)",
                xlabel="cumulative iterations", ylabel="(J − J*) / J*")
    axes[0].legend(frameon=False, fontsize=8)
    cond = out["newton"]["central_path"]
    axes[1].loglog([r["t"] for r in cond], [r["hessian_condition"] for r in cond], "o-",
                   color="#2a6fdb", linewidth=2)
    axes[1].set(title="Barrier Hessian condition number at each centred point",
                xlabel="barrier weight t", ylabel="κ(∇²F_t) (log)")
    for ax in axes:
        ax.grid(alpha=0.25, which="both")
    fig.tight_layout()
    fig.savefig(path/"first_order.png", dpi=150)
    plt.close(fig)


def markdown(out, label, reference, infeasible):
    n, k = out["newton"], out["newton_kkt"]
    rows = [("Barrier + Newton (reduced, null space)", n), ("Barrier + Newton, pure full steps",
            out["newton_pure"]), ("Barrier + equality-constrained Newton (KKT system)", k),
            ("… KKT system, infeasible start", out["newton_kkt_infeasible"])]
    for name, title in (("gradient_armijo", "Barrier + gradient descent (Armijo)"),
                        ("gradient_wolfe", "Barrier + gradient descent (Wolfe)"),
                        ("coordinate", "Barrier + coordinate descent (sweeps)")):
        if name in out:
            rows.append((title, out[name]))
    lines = [f"# Newton and barrier analysis: {label}", "",
             "Generated by `scripts/newton_analysis.py`; do not edit by hand.", "",
             f"Reference optimum J* = {reference:.10g} (Clarabel QP).", "",
             "| Method | J | Gap vs J* | Iterations | Barrier stages | Time (s) | Status |",
             "| --- | ---: | ---: | ---: | ---: | ---: | --- |"]
    for title, r in rows:
        lines.append(f"| {title} | {r['objective']:.8g} | {100*(r['objective']-reference)/reference:.2e} % | "
                     f"{r['iterations']:,} | {r['outer_stages']} | {r['wall_time_s']:.1f} | {r['status']} |")
    lines += ["", f"- Reduced problem: {n['variables']} variables; KKT system: {k['kkt_size']} "
              f"({k['variables']} accelerations + {k['equality_constraints']} equality multipliers); "
              f"{n['constraints']:,} inequality rows.",
              f"- KKT-route and null-space Newton iterates agree: max |J difference| over the "
              f"trace = {max(abs(x-y) for x, y in zip(n['trace']['objective'], k['trace']['objective'], strict=False)):.1e}.",
              f"- Infeasible start: equality residual {out['newton_kkt_infeasible']['trace']['equality_residual'][0]:.3g} "
              f"after the first step, {out['newton_kkt_infeasible']['final_equality_residual']:.1e} at the end.",
              "", "**Barrier parameter μ** (total Newton iterations, stages):", "",
              "| μ | Newton iterations | Stages | Status |", "| ---: | ---: | ---: | --- |"]
    lines += [f"| {r['mu']:g} | {r['iterations']} | {r['stages']} | {r['status']} |"
              for r in out["mu_sweep"]]
    cond = [r["hessian_condition"] for r in n["central_path"]]
    lines += ["", f"**Conditioning:** κ(∇²F_t) at the centred points grows from {cond[0]:.2e} "
              f"(first stage) to {cond[-1]:.2e} (last stage).", "",
              f"**Phase I on a {infeasible['duration_s']:g} s horizon:** {infeasible['result']}"
              + (f" — {infeasible['message']}" if "message" in infeasible else "."), ""]
    return "\n".join(lines)


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--config", type=Path, default=Path("configs/dla5-urban.json"))
    parser.add_argument("--synthetic", action="store_true")
    parser.add_argument("--drone", type=int, default=1, help="1-based drone of the real case")
    parser.add_argument("--first-order", choices=("auto", "yes", "no"), default="auto",
                        help="run gradient/coordinate descent (auto: synthetic only)")
    parser.add_argument("--first-order-budget", type=int, default=5000,
                        help="iterations (sweeps) per barrier stage for first-order methods")
    parser.add_argument("--infeasible-horizon", type=float, default=180.0)
    parser.add_argument("--output", type=Path)
    parser.add_argument("--write-doc", type=Path)
    args = parser.parse_args()
    if args.synthetic:
        scenario, corridor, _, name = synthetic_case()
    else:
        scenario, corridor, _, name = real_case(args.config, None, None)
        keep = args.drone-1
        scenario, corridor = copy.deepcopy(scenario), copy.deepcopy(corridor)
        for key in ("starts_m", "goals_m", "start_pads", "landing_pads"):
            scenario[key] = [scenario[key][keep]]
        for key in ("drone_cells", "interval_cell_ids", "guide_paths_xy_m"):
            corridor[key] = [corridor[key][keep]]
        name = f"{name}-drone{args.drone}"
    from safe_skies.solvers import solve_independent

    _, records = solve_independent(scenario, corridor)
    reference = records[0]["objective"]
    problem = ReducedProblem(scenario, corridor, 0)
    first_order = args.first_order == "yes" or (args.first_order == "auto" and args.synthetic)
    started = time.perf_counter()
    out = run(problem, first_order, args.first_order_budget)
    infeasible = infeasible_horizon(scenario, corridor, args.infeasible_horizon) \
        if not args.synthetic else infeasible_horizon(scenario, corridor, 20.0)
    output = args.output or Path("outputs/newton")/name
    output.mkdir(parents=True, exist_ok=True)
    figures(out, output, name, reference)
    summary = {"scenario": name, "reference_objective": reference, "infeasible_horizon": infeasible,
               "wall_time_s": time.perf_counter()-started,
               **{k: (strip(v) if isinstance(v, dict) else v) for k, v in out.items()}}
    (output/"analysis.json").write_text(json.dumps(summary, indent=2, allow_nan=False)+"\n")
    text = markdown(out, name, reference, infeasible)
    print(text)
    if args.write_doc:
        Path(args.write_doc).write_text(text, encoding="utf-8")
    print(f"Outputs: {output}/ (analysis.json, newton_barrier.png"
          + (", first_order.png)" if first_order else ")"))


if __name__ == "__main__":
    main()
