# Overhead model and independent baseline

**Superseded as the main demonstration on 5 November 2026.** This file records
the original two-drone hover-only regression. See `phase3-status.md` for the
current three-drone surface-flight corridor model and live height editor.

Implemented 3 November 2026. This completes the first overhead version of
Phases 2–3 and starts the verification/viewer work in Phases 5–6. General
multi-cell corridors and coordinated optimization are not implemented.

## Scenario policy

`configs/dla5-overhead.json` contains editable **demonstration assumptions**.
They are not sourced drone specifications or evidence of operational safety.
The selected real instance and its 64 OSM footprints are unchanged. The depot
footprint `way/547791516` has unknown height; its bounds relative to the depot
are approximately x=[-42.95,66.86], y=[-62.69,64.92] m. Launches therefore start
in hover above that building, rather than pretending its ground footprint is free.

| Parameter | Value / meaning |
| --- | --- |
| Unknown building height | 20 m for each of 37 unknown records, including depot |
| Largest observed height | 11.83 m across the other 27 records |
| Building margins | 3 m horizontal footprint inflation; 5 m vertical clearance |
| Corridor | Fixed local XY bounding box around endpoints plus 30 m; z=25–60 m |
| Start positions | Depot XY + (-6,0) and (+6,0) m, both z=30 m |
| Goal positions | Original stop XY, both z=30 m |
| Boundary velocity | Zero at both ends |
| Active-flight policy | Simultaneous separated hover starts; active through full horizon |
| Horizon / grid | 60 s / 60 intervals, dt=1 s |
| Velocity / acceleration limits | Per-axis 10 m/s and 3 m/s², not Euclidean caps |
| Required pairwise separation | 10 m |
| Verification tolerance | 1e-4 in the reported residual's units |
| Solver | Clarabel on a convex QP; solver is configurable |

The model excludes takeoff/landing, payload handoff, terrain and wind. Assuming
20 m for an unknown height does not establish an upper bound on the real roof.
Verification establishes feasibility under the saved assumptions only. All
mapped buildings are below this scenario's corridor floor; this model flies
over roofs rather than selecting routes between buildings.

The scenario builder rejects incompatible endpoint altitudes, overlapping
boundary hover positions and a corridor extending beyond the queried OSM bbox.
Modeled building heights and inflated footprints are saved separately; raw and
Phase 1 processed geometry retain their original heights and provenance.

## QP and continuous verification

For each drone independently, minimize

\[
J_i=\Delta t\sum_{k=0}^{T-1}\|a_{i,k}\|_2^2
\]

subject to rest-to-rest boundary states, component bounds and exact dynamics:

\[
p_{k+1}=p_k+\Delta t v_k+\tfrac12\Delta t^2a_k,
\qquad v_{k+1}=v_k+\Delta t a_k.
\]

Each interval uses constant acceleration. Its quadratic Bezier controls are
`p[k]`, `p[k] + dt*v[k]/2`, and `p[k+1]`. Constraining all three to the fixed
convex box certifies the entire arc. The independent verifier recomputes this
certificate from exported states, checks dynamics, boundary states, grid,
finite values, component bounds and altitude above every modeled roof plus
margin. Because component velocities are affine in time, their extrema occur
at interval endpoints. This building certificate is specific to overhead boxes,
not a general street-level footprint-intersection checker.

For each pair, relative motion is quadratic. The verifier minimizes squared
distance by evaluating interval endpoints and all real in-interval roots of
its cubic derivative. Dense playback samples are not used as a safety proof.

## Measured first result

| Measurement | Result |
| --- | ---: |
| Drone 1 / 2 solver status | optimal / optimal |
| Drone 1 control effort | 5.151602489 |
| Drone 2 control effort | 6.125426494 |
| Total control effort | 11.277028982 m²/s³ |
| Individual verification | pass |
| Maximum position dynamics residual | 4.90e-14 m |
| Continuous minimum pairwise distance | 9.922468220 m |
| Time of continuous minimum | 8.878538137 s |
| Minimum distance at grid knots | 9.924022455 m |
| Joint verification | fail: separation below 10 m |

Control effort is an energy proxy, not battery energy. No price-of-realism
value is reported because no coordinated result exists yet. Solve times and
installed versions are recorded per run in `metrics.json`.

## Reproduce and inspect

Reproduced on 7 November 2026 from a fresh `.venv` (Python 3.14): total effort 11.277029,
continuous minimum 9.922468 m at 8.8785 s, as recorded above. Instance ID is `dla5-n2-87ff14688b`.

```bash
.venv/bin/python scripts/solve_independent.py
.venv/bin/python -m pytest -q
.venv/bin/python -m ruff check src scripts tests
```

The script uses cached Phase 1 inputs, requires no download, and writes to
`outputs/independent/dla5-overhead/` by default:

- `instance.json`: scenario, original source instance/provenance and config.
- `buildings.local.json`: inflated local-metre footprints, source heights,
  modeled heights and assumed-height flags (not WGS84 GeoJSON).
- `corridors.json`: box bounds, halfspaces and fixed interval cell assignments.
- `trajectories.npz`: `time_s`, `position_m`, `velocity_m_s`, `acceleration_m_s2`.
- `metrics.json` and `verification.json`: solver logs, software versions,
  config hash, independently computed effort, residuals and continuous minima.
- `preview.html`: self-contained 3D and top-view playback, exact quadratic
  interpolation, play/pause and time slider. Orange marks assumed-height buildings.
- `diagnostics.png`: altitude, component motion limits and pairwise distance.

The runner removes old trajectory/verification/preview files before solving,
so an infeasible solve cannot leave a previous successful trajectory in place.
Individual and joint feasibility remain separate fields. A failed separation
check is expected in the independent baseline and does not invalidate its QPs.

All 17 tests (at that stage; 25 across the project now) and Ruff passed. Validation includes an analytical minimum-effort discrete double-integrator
case, an infeasible speed/horizon case, state corruption/nonfinite rejection,
an interior-arc corridor failure, linear and accelerating continuous collision
cases, a two-drone solve whose knots are separated but whose arcs collide, and
scenario height/launch/map rejection cases. The PNG is visually inspected;
browser interaction with the HTML is not yet manually tested.

## Next implementation

Implement SCP on exactly this scenario, keeping endpoints, duration, corridor,
component limits and separation fixed. Use deterministic directions for
coincident references, infinity-norm trust regions, penalized restoration slacks
and saved iteration history. Verify continuous separation after solving and add
constraints at violating interior times (or refine with a stated budget).
Only report a coordinated success after independent verification passes, then
compute the effort increase and add the comparison to playback. Course-method
comparisons, larger fleets and experiment sweeps follow afterward. (The planned Streamlit
frontend was replaced by the local HTTP viewer; see `phase3-status.md`.)
