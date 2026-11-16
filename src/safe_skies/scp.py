"""Coordinated multi-drone trajectories by sequential convex programming (SCP).

The hard problem adds ||p_i(t) - p_j(t)|| >= D for every drone pair and every time t.
That constraint is non-convex. Each SCP iteration replaces it, at a finite set of sample
times, by its linearization around the current reference trajectory:

    n^T (p_i(tau) - p_j(tau)) >= D - s,   n = d_ref / ||d_ref||,   s >= 0.

Because ||.|| is convex, n^T d <= ||d|| for every d, so the linearized constraint is an
inner approximation: an iterate with zero slack satisfies the true constraint at those
samples. Positions inside an interval are affine in the decision variables
(p_k + tau v_k + tau^2 a_k / 2), so samples may sit between knots; the exact continuous
check (`verification.pairwise_separation`) adds such samples where it finds violations.

Slack is penalized (merit = J + mu * sum(s)), an infinity-norm trust region keeps each
subproblem a QP, and steps are accepted by the ratio of actual to predicted merit decrease.
The physical objective J (control effort) is reported separately from the merit.
"""

import time

import cvxpy as cp
import numpy as np

from safe_skies.solvers import build_drone_qp, control_effort
from safe_skies.verification import pairwise_separation

DEFAULTS = {"scp_max_iterations": 50, "scp_trust_region_m": 20.0, "scp_penalty": 1e3,
            "scp_penalty_max": 1e7, "scp_activity_buffer_m": 5.0,
            "scp_refinement_rounds": 10, "scp_slack_tolerance": 1e-6,
            "scp_step_tolerance_m": 1e-3, "scp_objective_tolerance": 1e-6,
            "scp_stall_iterations": 5, "scp_stall_improvement_m": 1e-3,
            "scp_stall_penalty_factor": 100,
            "retiming_search": "exhaustive", "retiming_workers": 4}


def settings(cfg):
    return {key: cfg.get(key, value) for key, value in DEFAULTS.items()}


def positions_at(p, v, a, samples):
    """Numeric positions at (k, tau) samples for one drone."""
    k, tau = samples[:, 0].astype(int), samples[:, 1]
    return p[k]+tau[:, None]*v[k]+0.5*(tau**2)[:, None]*a[k]


def separation_directions(d, fallback, relative_velocity=None):
    """Unit reference directions, deterministic where d is (nearly) zero.

    At a coincident point the pair is best pushed apart sideways to its relative motion
    (pushing along it only moves the meeting point), so use relative_velocity x e_z, then
    relative_velocity x e_x, and only then the fixed pad-to-pad fallback.
    """
    norm = np.linalg.norm(d, axis=1)
    out = d/np.where(norm > 1e-6, norm, 1.0)[:, None]
    for row in np.flatnonzero(norm <= 1e-6):
        choice = fallback
        if relative_velocity is not None:
            for axis in ([0.0, 0, 1], [1.0, 0, 0]):
                side = np.cross(relative_velocity[row], axis)
                if np.linalg.norm(side) > 1e-6:
                    choice = side/np.linalg.norm(side)
                    break
        out[row] = choice
    return out


def pair_fallback(scenario, i, j):
    """Pad-to-pad direction, else +x: never skip separation at coincident points."""
    d = np.asarray(scenario["starts_m"][i], float)-np.asarray(scenario["starts_m"][j], float)
    if np.linalg.norm(d) < 1e-6:
        return np.array([1.0, 0.0, 0.0])
    return d/np.linalg.norm(d)


def initial_samples(trajectory, dt, separation, buffer):
    """Knot samples (interval k, tau=0, plus the final knot) where pairs come close."""
    p = trajectory["position_m"]
    n, steps = p.shape[0], p.shape[1]-1
    samples = {}
    for i in range(n):
        for j in range(i+1, n):
            distance = np.linalg.norm(p[i]-p[j], axis=1)
            close = np.flatnonzero(distance < separation+buffer)
            rows = {(min(k, steps-1), 0.0 if k < steps else dt) for k in close}
            samples[(i, j)] = rows
    return samples


def true_violation(trajectory, samples, separation):
    """Sum and max of max(0, D - ||d(tau)||) over the current sample set."""
    p, v, a = (trajectory[k] for k in ("position_m", "velocity_m_s", "acceleration_m_s2"))
    total, worst = 0.0, 0.0
    for (i, j), rows in samples.items():
        if not rows:
            continue
        array = np.array(sorted(rows))
        d = positions_at(p[i], v[i], a[i], array)-positions_at(p[j], v[j], a[j], array)
        gap = np.maximum(0.0, separation-np.linalg.norm(d, axis=1))
        total += float(gap.sum())
        worst = max(worst, float(gap.max()))
    return total, worst


class JointProblem:
    """Joint QP with parameters for directions, trust-region centre, radius and penalty."""

    def __init__(self, scenario, corridor, samples):
        cfg = scenario["config"]
        self.dt, self.separation = scenario["dt_s"], cfg["separation_m"]
        self.n = len(scenario["starts_m"])
        self.vars, constraints, effort = [], [], 0
        self.reference = []
        self.radius = cp.Parameter(nonneg=True)
        self.penalty = cp.Parameter(nonneg=True)
        for drone in range(self.n):
            # Every drone keeps all of its easy-problem constraints (dynamics, limits,
            # corridor); coordination only adds the separation rows below.
            p, v, a, cons = build_drone_qp(scenario, corridor, drone)
            ref = cp.Parameter(p.shape)
            # Trust region |p - p_ref| <= rho: the linearization is only trusted nearby.
            constraints += cons+[cp.abs(p-ref) <= self.radius]
            self.vars.append((p, v, a))
            self.reference.append(ref)
            effort = effort+control_effort(a, self.dt)
        self.samples = {pair: np.array(sorted(rows)) for pair, rows in samples.items() if rows}
        self.directions, slacks, self.separation_constraints = {}, [], {}
        for (i, j), array in self.samples.items():
            k, tau = array[:, 0].astype(int), array[:, 1]
            (pi, vi, ai), (pj, vj, aj) = self.vars[i], self.vars[j]
            tau_col, half = tau[:, None], 0.5*(tau**2)[:, None]
            # Relative position at time tau inside interval k: r + tau*dv + tau^2*da/2.
            # It is affine in the variables, so samples may sit between knots.
            relative = (pi[k]-pj[k])+cp.multiply(tau_col, vi[k]-vj[k]) \
                + cp.multiply(half, ai[k]-aj[k])
            direction = cp.Parameter((len(array), 3))
            slack = cp.Variable(len(array), nonneg=True)
            # Linearized separation n^T (p_i - p_j) >= D - s. Since ||d|| >= n^T d (a convex
            # function lies above its tangent), s = 0 implies the true ||p_i - p_j|| >= D.
            constraint = cp.sum(cp.multiply(direction, relative), axis=1) >= self.separation-slack
            constraints.append(constraint)
            self.separation_constraints[(i, j)] = constraint
            self.directions[(i, j)] = direction
            slacks.append(slack)
        self.slack_sum = cp.sum(cp.hstack(slacks)) if slacks else cp.Constant(0)
        self.effort = effort
        # Slack keeps every subproblem feasible; the penalty pushes it to zero.
        self.problem = cp.Problem(cp.Minimize(effort+self.penalty*self.slack_sum), constraints)
        self.fallbacks = {pair: pair_fallback(scenario, *pair) for pair in self.samples}

    def solve(self, trajectory, radius, penalty, solver):
        p, v, a = (trajectory[k] for k in ("position_m", "velocity_m_s", "acceleration_m_s2"))
        for drone in range(self.n):
            self.reference[drone].value = p[drone]
        for (i, j), array in self.samples.items():
            # Re-linearize: n = d/|d| at the current trajectory, for every sample.
            d = positions_at(p[i], v[i], a[i], array)-positions_at(p[j], v[j], a[j], array)
            k, tau = array[:, 0].astype(int), array[:, 1][:, None]
            dv = (v[i][k]+tau*a[i][k])-(v[j][k]+tau*a[j][k])
            self.directions[(i, j)].value = separation_directions(d, self.fallbacks[(i, j)], dv)
        self.radius.value, self.penalty.value = radius, penalty
        self.problem.solve(solver=solver, canon_backend=cp.SCIPY_CANON_BACKEND)
        if self.problem.status not in (cp.OPTIMAL, cp.OPTIMAL_INACCURATE):
            return None, self.problem.status, None
        candidate = {"time_s": trajectory["time_s"],
                     "position_m": np.array([x[0].value for x in self.vars]),
                     "velocity_m_s": np.array([x[1].value for x in self.vars]),
                     "acceleration_m_s2": np.array([x[2].value for x in self.vars])}
        predicted = float(self.effort.value)+penalty*float(self.slack_sum.value)
        return candidate, self.problem.status, predicted


def separation_multipliers(joint):
    """Lagrange multipliers of the linearized separation constraints of the last solve.

    By sensitivity analysis (OPT11), d(optimal value)/dD_safe = sum of these multipliers
    when the slack and trust region are inactive: the marginal control effort per metre of
    extra required separation.
    """
    return {pair: np.asarray(constraint.dual_value, float)
            for pair, constraint in joint.separation_constraints.items()}


def effort_of(trajectory, dt):
    return float(dt*np.sum(trajectory["acceleration_m_s2"]**2))


def solve_scp(scenario, corridor, initial):
    """Run SCP from `initial` (normally the independent solution).

    Returns (trajectory or None, history list, summary dict). The trajectory is the best
    accepted iterate; `summary["converged"]` and `summary["separation_satisfied"]` say
    whether it should be treated as a coordinated solution. Callers must still run the
    independent verifier before labelling anything feasible.
    """
    cfg = scenario["config"]
    opts = settings(cfg)
    dt, separation = scenario["dt_s"], cfg["separation_m"]
    tolerance = cfg["verification_tolerance"]
    samples = initial_samples(initial, dt, separation, opts["scp_activity_buffer_m"])
    current = {k: np.array(v) for k, v in initial.items()}
    radius, penalty = opts["scp_trust_region_m"], opts["scp_penalty"]
    history, rounds = [], 0
    joint = JointProblem(scenario, corridor, samples)
    started = time.perf_counter()
    summary = {"converged": False, "reason": "iteration limit"}
    stall, best_minimum = 0, -np.inf
    for iteration in range(opts["scp_max_iterations"]):
        tick = time.perf_counter()
        effort = effort_of(current, dt)
        violation, _ = true_violation(current, samples, separation)
        merit = effort+penalty*violation
        candidate, status, predicted = joint.solve(current, radius, penalty, cfg["solver"])
        record = {"iteration": iteration, "status": status, "trust_region_m": radius,
                  "penalty": penalty, "samples": int(sum(len(x) for x in joint.samples.values()))}
        if candidate is None:
            record.update(accepted=False, wall_time_s=time.perf_counter()-tick)
            history.append(record)
            radius *= 0.5
            if radius < opts["scp_step_tolerance_m"]:
                summary = {"converged": False, "reason": f"subproblem {status}"}
                break
            continue
        # Trust-region test: compare the true merit decrease (real distances) with the
        # decrease the linearized QP predicted; accept if at least 10 % of it was real.
        new_effort = effort_of(candidate, dt)
        new_violation, worst = true_violation(candidate, samples, separation)
        actual = merit-(new_effort+penalty*new_violation)
        expected = merit-predicted
        ratio = actual/expected if expected > 1e-12 else (1.0 if actual >= -1e-9 else -1.0)
        step = float(np.max(np.abs(candidate["position_m"]-current["position_m"])))
        accepted = ratio > 0.1
        record.update(effort=new_effort, merit=new_effort+penalty*new_violation,
                      max_sample_violation_m=worst, ratio=ratio, step_m=step,
                      accepted=accepted)
        if accepted:
            previous_effort, current = effort, candidate
            if ratio > 0.75:
                radius = min(radius*2, 1e3)
        else:
            radius *= 0.5
        pairs = pairwise_separation(current["position_m"], current["velocity_m_s"],
                                    current["acceleration_m_s2"], dt)
        minimum = min(pair["minimum_distance_m"] for pair in pairs)
        record.update(min_continuous_separation_m=minimum,
                      wall_time_s=time.perf_counter()-tick)
        history.append(record)
        # Early exit: with a large penalty and persistent violation, no progress in the
        # continuous minimum over several iterations means this timing cannot separate.
        if penalty >= opts["scp_stall_penalty_factor"]*opts["scp_penalty"] \
                and worst > opts["scp_slack_tolerance"]:
            stall = stall+1 if minimum <= best_minimum+opts["scp_stall_improvement_m"] else 0
        else:
            stall = 0
        best_minimum = max(best_minimum, minimum)
        if stall >= opts["scp_stall_iterations"]:
            summary = {"converged": False,
                       "reason": "stalled: separation not improving at high penalty"}
            break
        if not accepted:
            if radius < opts["scp_step_tolerance_m"]:
                summary = {"converged": False, "reason": "trust region collapsed"}
                break
            continue
        # Continuous refinement: add exact between-knot minima that still violate.
        added = False
        for pair in pairs:
            if pair["minimum_distance_m"] < separation-tolerance:
                k = min(int(pair["time_s"]//dt), cfg["intervals"]-1)
                row = (k, round(pair["time_s"]-k*dt, 12))
                if row not in samples[tuple(pair["drones"])]:
                    samples[tuple(pair["drones"])].add(row)
                    added = True
        if added and rounds < opts["scp_refinement_rounds"]:
            rounds += 1
            joint = JointProblem(scenario, corridor, samples)
            continue
        if worst > opts["scp_slack_tolerance"]:  # still violating: make slack costlier
            penalty = min(penalty*10, opts["scp_penalty_max"])
        settled = (step <= opts["scp_step_tolerance_m"] or abs(new_effort-previous_effort)
                   <= opts["scp_objective_tolerance"]*max(1.0, previous_effort))
        if minimum >= separation-tolerance and worst <= opts["scp_slack_tolerance"] and settled:
            summary = {"converged": True, "reason": "converged"}
            break
    pairs = pairwise_separation(current["position_m"], current["velocity_m_s"],
                                current["acceleration_m_s2"], dt)
    minimum = min(pair["minimum_distance_m"] for pair in pairs)
    summary.update(iterations=len(history), refinement_rounds=rounds,
                   effort=effort_of(current, dt), min_continuous_separation_m=minimum,
                   separation_satisfied=minimum >= separation-tolerance,
                   wall_time_s=time.perf_counter()-started)
    return current, history, summary


def _independent_effort(records):
    return float(sum(record["objective"] for record in records))


def _attempt(scenario, candidate_corridor, label):
    """One timing candidate: independent baseline, then SCP. Returns (audit entry, result).

    Module-level so candidates can run in worker processes.
    """
    from safe_skies.solvers import solve_independent

    n = len(scenario["starts_m"])
    baseline, records = solve_independent(scenario, candidate_corridor)
    entry = {"label": label, "launch_delay_intervals": candidate_corridor.get(
        "launch_delay_intervals", [0]*n)}
    if baseline is None:
        entry.update(status="independent_failed")
        return entry, None
    trajectory, history, summary = solve_scp(scenario, candidate_corridor, baseline)
    entry.update(status="ok" if summary["converged"] and summary["separation_satisfied"]
                 else "not_separated", independent_effort=_independent_effort(records),
                 coordinated_effort=summary["effort"],
                 min_continuous_separation_m=summary["min_continuous_separation_m"],
                 iterations=summary["iterations"], wall_time_s=summary["wall_time_s"])
    return entry, {"corridor": candidate_corridor, "baseline": baseline,
                   "baseline_records": records, "trajectory": trajectory, "history": history,
                   "summary": summary, "label": label, "feasible": entry["status"] == "ok"}


def _attempt_star(arguments):
    return _attempt(*arguments)


def coordinate(scenario, corridor):
    """Coordinated solve: SCP under the given timing, then staggered-launch re-timing.

    Under a fixed cell-to-interval assignment two drones sharing a narrow corridor can be
    forced to occupy it at the same time, making the SCP subproblems infeasible (persistent
    slack). Cell timing is a preprocessing choice, not a physical constraint, so we search
    launch delays (`retiming_delays_s`, applied to drones in conflicting pairs) and keep the
    verified-separation candidate with the lowest control effort. Delays compound greedily
    for up to N-1 rounds when one delay is not enough.

    Returns a dict with the chosen corridor, its independent baseline (same timing), the
    coordinated trajectory, SCP history/summary and an audit of every candidate tried.
    """
    from safe_skies.planning import retime_launch

    cfg, dt = scenario["config"], scenario["dt_s"]
    delays = [max(1, int(round(s/dt))) for s in cfg.get("retiming_delays_s", [2, 4, 8, 16])]
    n = len(scenario["starts_m"])
    candidates = []

    def attempt(candidate_corridor, label):
        entry, result = _attempt(scenario, candidate_corridor, label)
        candidates.append(entry)
        return result

    best = attempt(corridor, "fixed timing")
    frontier = best
    for _ in range(n-1):
        if best is not None and best["feasible"]:
            break
        if frontier is None:
            break
        pairs = pairwise_separation(frontier["baseline"]["position_m"],
                                    frontier["baseline"]["velocity_m_s"],
                                    frontier["baseline"]["acceleration_m_s2"], dt)
        pairs += pairwise_separation(frontier["trajectory"]["position_m"],
                                     frontier["trajectory"]["velocity_m_s"],
                                     frontier["trajectory"]["acceleration_m_s2"], dt)
        drones = sorted({d for pair in pairs
                         if pair["minimum_distance_m"] < cfg["separation_m"]
                         for d in pair["drones"]})
        results = []
        first = settings(cfg)["retiming_search"] == "first-feasible"
        # "first-feasible" tries the smallest delays first and stops at the first verified
        # candidate (fast, for interactive use); "exhaustive" keeps the lowest-effort one.
        order = ([(d, x) for x in delays for d in drones] if first
                 else [(d, x) for d in drones for x in delays])
        jobs = []
        for drone, delay in order:
            try:
                retimed = retime_launch(frontier["corridor"], drone, delay)
            except ValueError:
                continue
            jobs.append((retimed, f"delay drone {drone+1} by {delay*dt:g} s"))
        workers = int(settings(cfg)["retiming_workers"])
        if first or workers <= 1 or len(jobs) <= 1:
            for retimed, label in jobs:
                result = attempt(retimed, label)
                if result is not None:
                    results.append(result)
                    if first and result["feasible"]:
                        break
        else:  # independent candidates: solve in parallel, keep the audit order
            import multiprocessing
            from concurrent.futures import ProcessPoolExecutor

            with ProcessPoolExecutor(max_workers=min(workers, len(jobs)),
                                     mp_context=multiprocessing.get_context("spawn")) as pool:
                outcomes = list(pool.map(_attempt_star,
                                         [(scenario, retimed, label) for retimed, label in jobs]))
            for entry, result in outcomes:
                candidates.append(entry)
                if result is not None:
                    results.append(result)
        feasible = [r for r in results if r["feasible"]]
        if feasible:
            best = min(feasible, key=lambda r: r["summary"]["effort"])
            break
        if not results:
            break
        frontier = max(results, key=lambda r: r["summary"]["min_continuous_separation_m"])
        best = frontier
    if best is None:
        return {"feasible": False, "candidates": candidates}
    best["candidates"] = candidates
    best["independent_effort"] = _independent_effort(best["baseline_records"])
    return best
