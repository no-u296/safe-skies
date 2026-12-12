"""Duality on real solutions: shadow prices of the speed limit and of the separation.

Lagrange multipliers (OPT11) are sensitivities of the optimal value. This script reads a
saved coordinated run (from `solve_coordinated.py`) and reports:

1. Independent easy QPs: which constraint families bind (speed, acceleration, corridor)
   and dJ/dv_max = -sum(lambda_speed), checked against a finite difference of re-solves.
   A limit that never binds has a zero price (complementary slackness).
2. Coordinated (SCP) solution: dJ/dD_safe = sum(lambda_separation) of the converged
   linearized subproblem, checked against SCP re-solves at D_safe +/- delta with the same
   pads, timing and corridors.

    python scripts/shadow_prices.py [--run outputs/coordinated/dla5-urban-n3] [--write-doc FILE]
"""

import argparse
import copy
import json
from pathlib import Path

import cvxpy as cp
import numpy as np

from safe_skies.scp import (
    JointProblem,
    effort_of,
    initial_samples,
    separation_multipliers,
    settings,
    solve_scp,
)
from safe_skies.solvers import build_drone_qp, control_effort, solve_independent
from safe_skies.verification import pairwise_separation


def load_run(run):
    scenario = json.loads((run/"instance.json").read_text())
    corridors = json.loads((run/"corridors.json").read_text())
    original = json.loads((run/"corridors-original.json").read_text())
    data = np.load(run/"trajectories.npz")
    coordinated = {"time_s": data["time_s"],
                   **{k: data[f"coordinated_{k}"] for k in ("position_m", "velocity_m_s",
                                                            "acceleration_m_s2")}}
    return scenario, corridors, original, coordinated


def speed_price(scenario, corridor, delta):
    """dJ/dv_max from the duals of |v| <= v_max, and the central finite difference."""
    cfg, dt = scenario["config"], scenario["dt_s"]
    families = {"speed": 6, "acceleration": 7}
    rows, total_price = [], 0.0
    for drone in range(len(scenario["starts_m"])):
        _, _, a, constraints = build_drone_qp(scenario, corridor, drone)
        problem = cp.Problem(cp.Minimize(control_effort(a, dt)), constraints)
        problem.solve(solver=cfg["solver"], canon_backend=cp.SCIPY_CANON_BACKEND)
        corridor_duals = np.concatenate([np.ravel(c.dual_value) for c in constraints[8:]])
        entry = {"drone": drone+1, "objective": float(problem.value)}
        for name, index in families.items():
            dual = np.ravel(constraints[index].dual_value)
            entry[f"{name}_binding"] = int(np.sum(dual > 1e-6))
            entry[f"{name}_multiplier_sum"] = float(dual.sum())
        entry["corridor_binding"] = int(np.sum(corridor_duals > 1e-6))
        total_price -= entry["speed_multiplier_sum"]
        rows.append(entry)
    efforts = []
    for sign in (+1, -1):
        changed = copy.deepcopy(scenario)
        changed["config"]["velocity_component_limit_m_s"] += sign*delta
        _, records = solve_independent(changed, corridor)
        efforts.append(sum(r["objective"] for r in records))
    return {"per_drone": rows, "dJ_dvmax_dual": total_price,
            "dJ_dvmax_finite_difference": (efforts[0]-efforts[1])/(2*delta), "delta": delta}


def separation_price(scenario, corridor, trajectory, delta):
    """dJ/dD_safe = sum of separation multipliers at the converged SCP point."""
    cfg, dt = scenario["config"], scenario["dt_s"]
    separation = cfg["separation_m"]
    samples = initial_samples(trajectory, dt, separation, settings(cfg)["scp_activity_buffer_m"])
    for pair in pairwise_separation(trajectory["position_m"], trajectory["velocity_m_s"],
                                    trajectory["acceleration_m_s2"], dt):
        k = min(int(pair["time_s"]//dt), cfg["intervals"]-1)
        samples[tuple(pair["drones"])].add((k, round(pair["time_s"]-k*dt, 12)))
    joint = JointProblem(scenario, corridor, samples)
    candidate, status, _ = joint.solve(trajectory, 1e3, 1e7, cfg["solver"])
    multipliers = separation_multipliers(joint)
    by_pair = {f"{i+1}-{j+1}": float(m.sum()) for (i, j), m in multipliers.items()}
    step = float(np.max(np.abs(candidate["position_m"]-trajectory["position_m"])))
    efforts, base = {}, effort_of(trajectory, dt)
    for sign in (+1, -1):
        changed = copy.deepcopy(scenario)  # same pads, timing and corridors: only D changes
        changed["config"]["separation_m"] = separation+sign*delta
        _, _, summary = solve_scp(changed, corridor, trajectory)
        efforts[sign] = summary["effort"] if summary["separation_satisfied"] else None
    differences = {}
    if efforts[1] is not None:
        differences["forward"] = (efforts[1]-base)/delta
    if efforts[-1] is not None:
        differences["backward"] = (base-efforts[-1])/delta
    if len(differences) == 2:
        differences["central"] = (efforts[1]-efforts[-1])/(2*delta)
    return {"status": status, "resolve_step_m": step, "objective": base,
            "resolve_objective": effort_of(candidate, dt),
            "dJ_dD_dual": float(sum(m.sum() for m in multipliers.values())),
            "by_pair": by_pair, "dJ_dD_finite_differences": differences, "delta": delta,
            "effort_at_D_plus": efforts[1], "effort_at_D_minus": efforts[-1]}


def markdown(speed, sep, run):
    lines = [f"# Shadow prices (duality): {run.name}", "",
             "Generated by `scripts/shadow_prices.py`; do not edit by hand.", "",
             "## Independent QPs: which limits bind", "",
             "| Drone | J | Speed rows binding | Σλ speed | Accel. rows binding | Σλ accel. | Corridor rows binding |",
             "| ---: | ---: | ---: | ---: | ---: | ---: | ---: |"]
    for r in speed["per_drone"]:
        lines.append(f"| {r['drone']} | {r['objective']:.4f} | {r['speed_binding']} | "
                     f"{r['speed_multiplier_sum']:.4f} | {r['acceleration_binding']} | "
                     f"{r['acceleration_multiplier_sum']:.2e} | {r['corridor_binding']} |")
    lines += ["", f"**Price of the speed limit:** dJ/dv_max = −Σλ_speed = "
              f"{speed['dJ_dvmax_dual']:.4f} m²/s³ per m/s; finite difference "
              f"(±{speed['delta']} m/s) = {speed['dJ_dvmax_finite_difference']:.4f}.", "",
              "## Coordinated solution: price of separation", "",
              f"dJ/dD_safe = Σλ_separation = **{sep['dJ_dD_dual']:.4f} m²/s³ per metre** "
              f"(by pair: {', '.join(f'{k}: {v:.4f}' for k, v in sep['by_pair'].items())}).", ""]
    fd, d = sep["dJ_dD_finite_differences"], sep["delta"]
    if fd:
        lines.append(f"Finite differences of SCP re-solves at D_safe ± {d} m (same pads, timing and "
                     "corridors): " + ", ".join(f"{k} {v:.4f}" for k, v in fd.items()) + ".")
    for sign, key in ((+1, "effort_at_D_plus"), (-1, "effort_at_D_minus")):
        if sep[key] is None:
            lines.append(f"At D_safe {'+' if sign > 0 else '−'}{d} m SCP did not reach separation "
                         "under this timing, so that side has no finite difference. This is not "
                         "a proof of infeasibility.")
    lines += ["", f"The multipliers come from re-solving the converged linearized subproblem at the "
              f"reported solution (J {sep['objective']:.6f} → {sep['resolve_objective']:.6f}, "
              f"max move {sep['resolve_step_m']:.1f} m along a nearly flat valley of near-optimal "
              "trajectories). These are local sensitivities of a linearized subproblem, "
              "not guaranteed derivatives of the globally optimized non-convex problem.", ""]
    return "\n".join(lines)


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--run", type=Path, default=Path("outputs/coordinated/dla5-urban-n3"))
    parser.add_argument("--speed-delta", type=float, default=0.25)
    parser.add_argument("--separation-delta", type=float, default=0.25)
    parser.add_argument("--write-doc", type=Path)
    args = parser.parse_args()
    if not (args.run/"trajectories.npz").exists():
        raise SystemExit(f"No saved run in {args.run}; run scripts/solve_coordinated.py first")
    scenario, corridors, original, coordinated = load_run(args.run)
    speed = speed_price(scenario, original, args.speed_delta)
    sep = separation_price(scenario, corridors, coordinated, args.separation_delta)
    (args.run/"shadow_prices.json").write_text(json.dumps({"speed": speed, "separation": sep},
                                                          indent=2, allow_nan=False)+"\n")
    text = markdown(speed, sep, args.run)
    print(text)
    if args.write_doc:
        Path(args.write_doc).write_text(text, encoding="utf-8")


if __name__ == "__main__":
    main()
