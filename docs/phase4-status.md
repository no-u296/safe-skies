# Phase 4: coordinated flights (the hard problem)

Implemented 7 November 2026. This is the current handoff for the hard problem. The easy
problem and the scenario it runs on are described in `phase3-status.md`.

## Result on the main scenario (`dla5-urban-n3`)

| Measurement | Independent (original timing) | Independent (same timing) | Coordinated (SCP) |
| --- | ---: | ---: | ---: |
| Control effort J (m²/s³) | 89.124611 | 88.804168 | **88.825898** |
| Pair 1–2 minimum | 9.285 m | — | 10.000 m |
| Pair 1–3 minimum | **1.946 m** | — | 10.000 m |
| Pair 2–3 minimum | 18.152 m | — | 11.389 m |
| Joint feasibility (verifier) | fail | fail | **pass** |

- **Price of realism: +0.0245 %.** This is coordinated against the independent solve with
  the *same* timing, the matching formulation.
- **Against the original-timing baseline:** −0.335 %. Re-timing alone lowered the
  independent optimum, because the original interval allocation is a heuristic, not optimal.
- **Selected timing:** drone 3 launches 16 s later. Under the original timing SCP cannot
  separate the drones. It stalls at 6.98 m with persistent slack, because drones 1 and 3
  share a ≤10 m wide, 4 m tall corridor north of the depot at the same moment.
- **Run time:** about 98 s when first measured, mostly spent searching the 12 launch-delay
  candidates (3 drones × 4 delays); about 50 s after the Phase 6 speedups. The
  selected SCP converges in 5 iterations.

Reproduce:

```bash
.venv/bin/python scripts/solve_coordinated.py               # outputs/coordinated/dla5-urban-n3/
.venv/bin/python scripts/solve_independent.py --coordinate  # overhead regression
.venv/bin/python scripts/run_experiments.py                 # sweeps, outputs/experiments/
```

The overhead regression also verifies. Its 9.922 m minimum becomes 10.000 m, with a price
of realism of +0.0002 %.

## Formulation

Decision variables, dynamics, limits and corridors are exactly the easy problem's, built per
drone by `solvers.build_drone_qp`. The objective is Σᵢ dt Σₖ ‖aᵢₖ‖². The hard problem adds

‖pᵢ(t) − pⱼ(t)‖ ≥ D_safe  for every pair i < j and every t ∈ [0, T],

which is non-convex: the feasible set is the outside of a ball.

### SCP linearization (`scp.py`)

At a sample time τ inside interval k, the position
pᵢ(τ) = pᵢₖ + τvᵢₖ + ½τ²aᵢₖ is affine in the variables. Around the reference trajectory, with
relative position d̂ and n̂ = d̂/‖d̂‖, each sample gets

n̂ᵀ(pᵢ(τ) − pⱼ(τ)) ≥ D_safe − s,  s ≥ 0.

- **Why it's safe:** by Cauchy–Schwarz, n̂ᵀd ≤ ‖d‖ for every d. The linearization is
  therefore an **inner approximation**: zero slack implies the true constraint holds at that
  sample.
- **Coincident references** (‖d̂‖ ≈ 0): n̂ is set perpendicular to the relative velocity
  (v × e_z, then v × e_x), else the pad-to-pad direction. Pushing *along* the relative motion
  only moves the meeting point; a test case demonstrates this.

### Samples and continuous refinement

- **Initial samples:** every knot where the reference distance is below D_safe + 5 m.
- **Refinement:** after each accepted step, the exact verifier routine
  `verification.pairwise_separation` finds each pair's continuous minimum. Squared distance
  is quartic per interval, so the minimum comes from the roots of its cubic derivative. Any
  violating (interval, τ) is added as a new sample and the QP is rebuilt, up to
  `scp_refinement_rounds` (10) times.
- **No knot-only claim:** a solution is never reported from knot samples alone.

### Merit, trust region and acceptance

- **Merit:** J + μ·Σ violation, where μ starts at 1e3 and is multiplied by 10 while slack
  persists (capped at 1e7). The physical J is reported separately.
- **Trust region:** ‖p − p_ref‖∞ ≤ ρ, starting at ρ = 20 m. Each subproblem stays a convex
  QP (Clarabel), with direction, centre, ρ and μ held in `cp.Parameter`s.
- **Acceptance:** a step is accepted if (actual merit decrease)/(predicted decrease) > 0.1.
  ρ doubles above 0.75 and halves on rejection.
- **Convergence:** zero sampled violation (≤ 1e-6), a verified continuous minimum, and a
  step ≤ 1e-3 m or a relative change in J ≤ 1e-6. Limit: 50 iterations.

### Re-timing (`planning.retime_launch`, `scp.coordinate`)

The corridor fixes which cell each interval uses. That makes the problem convex, but it
also fixes *when* each drone is where. If SCP ends with slack, the outer search tries
launch delays for drones in violating pairs:

- **Delay values:** {2, 4, 8, 16} s, set by `retiming_delays_s`.
- **How a delay works:** extra intervals in the takeoff cell, taken from the longest transit
  cells. Every cell keeps ≥ 6 intervals and the horizon is unchanged.
- **Selection:** it keeps the lowest-J candidate that passes. If none passes, delays compound
  greedily for up to N−1 rounds.
- **Physics unchanged:** cell geometry, and therefore every obstacle certificate, is
  unchanged. Pads, horizon, limits, corridors and D_safe are identical in the baseline and
  coordinated solves.
- **Audit trail:** every candidate is recorded in `metrics.json` under
  `coordination_candidates`.

## Experiments (`scripts/run_experiments.py`, `outputs/experiments/`)

| Case | Timing selected | J indep. (same timing) | J coordinated | Price of realism | Indep. min sep. |
| --- | --- | ---: | ---: | ---: | ---: |
| N=2 (stops LY, HT) | fixed | 71.4756 | 71.4838 | +0.011 % | 9.285 m |
| N=3, D=10 m (main) | drone 3 +16 s | 88.8042 | 88.8259 | +0.025 % | 1.946 m |
| N=3, D=5 m | fixed | 89.7710 | 89.7994 | +0.032 % | 1.964 m |
| N=3, D=15 m | fixed | 88.6780 | 88.6780 | 0.000 % | 15.308 m (already feasible) |
| N=3, D=20 m | fixed | 90.5269 | 103.9156 | **+14.79 %** | 8.990 m |
| N=3, T=270 s | fixed | 59.7844 | 59.9510 | +0.279 % | 7.287 m |
| N=3, T=300 s | fixed | 41.8928 | 44.1258 | **+5.33 %** | 3.082 m |
| N=3, T=180 / 210 s | — | infeasible | — | — | the independent QP is infeasible |

Reading the table:

- **When coordination is cheap:** when conflicts happen briefly near the depot, coordination
  costs a fraction of a percent. A staggered launch or a small deviation is enough.
- **When it costs more:** large separations (20 m) and slow, long flights (300 s) cost
  5–15 %. Longer horizons keep the drones close together for longer near the shared departure
  corridor.
- **D_safe confound:** pads are chosen at least D_safe apart, so the pads, and therefore the
  independent baseline, change with D_safe. Each row's price of realism compares like with
  like. The D=15 m pads happen to separate the flights already.
- **Shortest horizon:** 240 s is close to the shortest feasible horizon for the 1.64 km
  route under the 10 m/s per-axis limit.

## Saved outputs (`outputs/coordinated/<id>/`)

- **Inputs used:** `instance.json` and `buildings.local.json`.
- **Corridors:** `corridors.json` holds the corridors used, including any
  `launch_delay_intervals`. `corridors-original.json` holds the original timing.
- **`trajectories.npz`:** `independent_*`, `independent_same_timing_*` and `coordinated_*`
  arrays, each with position, velocity and acceleration, plus `time_s`.
- **`verification.json`:** all three verifier reports.
- **`scp_history.json`:** per-iteration J, merit, worst violation, continuous minimum, ρ, μ,
  sample count, ratio and acceptance.
- **`metrics.json`:** objectives, price of realism (both definitions), timing, candidates,
  software versions and input hash.
- **Figures:** `separation.png` (independent against coordinated distance per pair),
  `scp_convergence.png` and `diagnostics.png`.

A run that fails verification raises, keeps its metrics and removes `trajectories.npz`.

## Viewer

`scripts/viewer.py` now runs the coordinated pipeline on start and after every height edit.

- **Toggle:** *Show* switches between the coordinated solution and the independent baseline,
  on the same axes and timeline.
- **Conflict markers:** separation conflicts are marked with a red ✕ in 3D and on the map.
- **Verification panel:** shows the verified/failed badge, price of realism and launch delays.
- **Fallback:** if coordination fails, the viewer falls back to the independent run and shows
  the reason.
- **Later additions** (result cache, key-results strip, telemetry, keyboard playback, camera
  presets): see [viewer.md](viewer.md).

## Tests

`tests/test_scp.py` covers:

- a head-on conflict repaired at a cost of at least the independent cost;
- a between-knot exact collision found by refinement, which also exercises the
  coincident-point direction;
- finite fallback directions;
- an impossible 2 m tube reported as failure rather than faked;
- re-timing that keeps the horizon and the minimum cell lengths.

The viewer HTTP test asserts both modes and a verified coordinated result. The Node UI test
covers the toggle and conflict listing.

## Limits

- **Local solution:** SCP gives a locally optimal, verified-feasible solution, not a global
  one.
- **Timing search:** the delay search is a heuristic over a small set.
- **Pad selection:** it depends on D_safe, as noted above.
- **Not modeled:** wind, terrain, battery physics and route assignment.
- **Course-method comparison:** now implemented; see `phase5-status.md`.
- **Still open:** run the N = 5 case (`run_experiments.py --include-n5`).
