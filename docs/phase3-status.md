# Surface flights, convex corridors and height editing

Updated 5 November 2026. This is the current implementation handoff. The earlier
hover-only overhead example remains a regression; it is no longer the main demo.

## Real-data instance

Expanded DLA5 cache bbox (south/west/north/east):
`33.932, -117.307, 33.952, -117.282`. The 1,511 raw elements reconstruct into
1,510 footprints: 728 explicit heights, 591 levels × 3 m, and 191 unknown.
Raw cache SHA-256 (retrieved 7 November 2026):
`0fd6297767365cbde28acd1042acb76135a7eb5fcb1430a037b69231fbbc469c`; the 5 November
retrieval had a different checksum with the same element count (Overpass is live).
Source unknown heights remain null; scenario assumptions/overrides are separate.

All selected stops come from the original real route
`RouteID_168613ad-a0f2-45f8-92d4-3b49af746dfc`:

| Drone | Stop | Original depot distance | Straight-line footprint intersections |
| --- | --- | ---: | ---: |
| 1 | LY | 1,640.326 m | 21 |
| 2 | HT | 1,091.869 m | 19 |
| 3 | EN | 1,563.352 m | 17 |

Selection: retain same-route stops 600–1,800 m away inside the cache with an
edge setback; rank by intersections, tie-break by distance/stop ID, require
150 m spacing. The complete qualifying ranking is in `candidate-audit.json`.
Intersection counts refer to direct ground-plane lines, not optimized 3D collisions.

## Run the editor

```bash
.venv/bin/python scripts/viewer.py
```

Open **http://127.0.0.1:8765** in a browser. The backend serves installed Plotly
assets locally and needs no network once inputs are cached. Opening HTML as
source does not execute the Python backend. Initial planning takes
about 15–45 seconds depending on the machine.

- Right-click an orange building in the top view or a hovered building in 3D.
  Queue an individual height. Shift-click/right-click selects multiple buildings.
- Select all unknown, enter 5 m under addition, then Queue addition for +5 m
  across all 191 eligible buildings. Absolute bulk heights and reset are supported.
- Apply edits & optimize stops playback, saves overrides, removes the previous
  flight, rebuilds corridors, solves new QPs and independently verifies them.
- Queued edits are labeled unapplied; the existing flight still uses applied
  heights until submission. Failed jobs show no current trajectory.
- Submitted overrides persist across restarts in
  `outputs/viewer/dla5-urban-n3/height-overrides.json`, even if that solve fails.
- Explicit/levels-derived heights are read-only. Manual values must be finite,
  positive and at most 300 m. Original OSM data is never changed.

The display includes solid buildings, translucent corridors, optional guides,
surface pads, playback/time slider, phase labels and verification summaries.
Height ×6 is explicitly display-only; coordinates remain in metres. The map
supports wheel zoom, drag pan and double-click fit. Playback uses exact
constant-acceleration interpolation, not linear position interpolation.

Height edits need not alter a path when obstacle constraints stay inactive.
A real regression setting the unknown depot roof to 3 m changed cell counts
from 8/22/7 to 7/22/6 and effort from 89.124611 to 82.061136; both passed
individual verification. This compares different height assumptions, not SCP
coordination costs. A synthetic wall-height edit also changes a detouring path
into a verified direct flight.

## Surface endpoints and corridor model

Ground is z=0. Launch prefers nearby mapped free ground beside the depot,
with separation between start pads; delivery prefers nearby free ground at
the source dropoff. These are lawn/open-space proxies: OSM footprints cannot
establish lawn type, ownership or accessibility. Reference coordinates, offsets
and surface assumptions are saved. If the ground search within 100 m fails,
a terrace on the containing building can be used at its modeled roof height.
Only that roof has an explicit terminal-contact exception; other obstacles
retain their clearance. Going below the owning roof remains invalid. If
neither surface is feasible, the planner fails explicitly.

The default uses ground for all six endpoints. Start offsets from the depot
are 49.49 m, 52 m and 52 m (the source coordinate is inside a warehouse).
Delivery offsets are zero. All boundary velocities are zero. Flights are
simultaneously active for the full horizon. Flat terrain, usable ground/roof
surfaces and point-model contact are assumptions; payload handoff and rotor
physics are excluded.

`configs/dla5-urban.json` specifies 240 seconds / 240 intervals, per-axis speed
10 m/s and acceleration 3 m/s², separation 10 m, horizontal building inflation
3 m and vertical margin 2 m. Initial unknown heights are 20 m. These are editable
course-model choices, not cited vehicle specifications.

Each drone gets a narrow takeoff prism, connected convex transit prisms, and
a landing prism. Transit is normally 8–12 m above local ground; terrace endpoints
can raise it within the 60 m ceiling. Buildings reaching the band block the
guide, while sufficiently low roofs can be overflown. A visibility graph with
A* chooses a guide around inflated obstacles, inside a 180 m padded search area
clipped to cached coverage. Guide inflation adds 5 m; prism half-width is at
most 5 m and shrinks using obstacle/map distance. Every complete prism is checked
against all modeled buildings. No global 3D-route optimality is claimed.

At least six intervals are reserved per cell; remaining intervals are allocated
by guide length. Cell assignment is fixed before the QP. At a transition, the
shared knot lies in both cells. Exact double-integrator dynamics and component
bounds apply. The objective is `dt * sum(||a||²)`, a control-effort proxy.

Each arc's three quadratic Bezier controls are constrained to its assigned
convex prism, certifying continuous containment. The independent verifier
recomputes those controls, residuals, endpoints and limits and rechecks every
prism against building geometry/roof heights. Pairwise minima use exact quartic
squared-distance stationary points, independently of playback sampling.

## Default measured result

| Measurement | Result |
| --- | --- |
| Solver statuses | optimal / optimal / optimal |
| Cell counts | 8 / 22 / 7 |
| Total effort | 89.124611162 m²/s³ |
| Individual continuous/building/corridor verification | pass |
| Maximum position dynamics residual | about 1.2e-12 m |
| Pair 1–2 minimum | 9.285433 m at 10.303629 s |
| Pair 1–3 minimum | 1.946176 m at 20.566185 s |
| Pair 2–3 minimum | 18.152267 m at 14.327060 s |
| Joint feasibility | fail: independent flights conflict |

SCP is now implemented (see `phase4-status.md`). Individual building-clearance success is not coordinated
multi-drone feasibility. The viewer exposes this distinction.

## Reproduction and validation

Verified on 7 November 2026 on Python 3.14 from a fresh `.venv` (`bash scripts/setup.sh`).
The data is tracked in Git, so no download is needed:

```bash
.venv/bin/python scripts/solve_corridors.py   # ~15-20 s; CLI solve plus saved figures
.venv/bin/python -m pytest -q                 # 30 passed (about 1 minute)
node tests/check_viewer_ui.cjs
.venv/bin/python -m ruff check src scripts tests
.venv/bin/python scripts/viewer.py            # then open http://127.0.0.1:8765
```

The CLI writes to `outputs/corridors/dla5-urban-n3/`; the editor writes its run
to `outputs/viewer/dla5-urban-n3/run/` (finished results are also cached for reuse; see
[viewer.md](viewer.md)). Bundles include source provenance,
modeled heights/overrides, corridor halfspaces/assignments, guide paths,
trajectory arrays, software versions, input-geometry hash, metrics and checks.
Failed runs remove stale trajectory arrays and retain failure metadata.

The reproduced run matches the table above exactly: statuses optimal ×3, total effort
89.1246111624072, pair minima 9.285433 / 1.946176 / 18.152267 m, joint feasibility failing.
The live viewer was also exercised over HTTP: the initial solve completes, an override on a
recorded-height building is rejected with a 400, and a bulk edit of all 191 unknown
heights to 25 m re-solves successfully (unchanged path, since those constraints are inactive).

30 Python tests pass, including actual HTTP bulk-edit/re-solve requests,
persistence, protected-height rejection and removal of old results. Node tests
exercise right-click hit selection, multiselection, atomic bulk validation,
restart and failure state with DOM/canvas stubs. Ruff and JS syntax checks pass.
The overview and diagnostics PNGs have been visually inspected. Full browser/WebGL
interaction (real right-click on the 3D scene) is not yet manually verified.

To rebuild the inputs from sources instead of using the tracked data, see
[data/README.md](../data/README.md) and the "Rebuilding the data" section of the README.

Done since: SCP on this surface-flight scenario, with comparison playback and the
price of realism; see `phase4-status.md`. Still open: the course-method experiments.
