# Flight laboratory (interactive viewer)

`scripts/viewer.py` serves a loopback-only web app (default <http://127.0.0.1:8765>) that runs the
same pipeline as the CLI scripts (independent QPs, coordinated SCP, continuous-time verification)
and lets you edit assumed building heights and re-optimize. It is a front end to the solver, not a
separate model: successful coordination uses `run_coordinated_experiment`; the fallback uses
`run_corridor_experiment`.

```bash
python scripts/viewer.py                                   # main scenario, dla5-urban-n3
python scripts/viewer.py --config configs/dla5-corridors.json --port 8800   # small, fast scenario
```

Options: `--config` (scenario JSON), `--output` (default `outputs/viewer/dla5-urban-n3`), `--port`.

## What is on screen

| Area | What it shows |
| :--- | :--- |
| **Key results strip** | Status (Verified / Feasible / Conflicts), control effort J, price of realism, closest pair against D_safe, launch delays, solve time (or ⚡ cached). |
| **3D scene** | Buildings (grey = recorded, orange = unknown height, purple = manual), corridor cells, trajectories, pads, red ✕ at separation conflicts. **Iso / Top / Side** buttons set the camera. |
| **Show** selector | *Coordinated (SCP)* or *Independent baseline*, on the same axes and timeline. |
| **Playback** | Play/Pause, time slider, **speed 1×–16×**. |
| **Top-view map** | Whole route faint, **already-flown part bold**, drone dots, corridors, conflicts. Hovering a building shows its ID, height and whether it is editable. |
| **Live telemetry** (sidebar) | Per drone: phase, altitude, speed. Per pair: current distance, flagged **TOO CLOSE** below D_safe. |
| **Verification** (sidebar) | Verified/failed badge, price of realism, timing, every pairwise minimum with its time. |
| **Height assumptions** | Edit the 191 unknown-height buildings, then **Apply N edits & optimize** (the button turns orange while edits are queued). |

### Keyboard

| Key | Action |
| :--- | :--- |
| Space | Play / pause |
| ← / → | Step 1 s (hold Shift: 10 s) |
| Home | Back to t = 0 |

Shortcuts are ignored while typing in a number field. Map controls: right-click selects a building
(Shift for several), wheel zooms, drag pans, double-click fits.

## Result cache

A full coordinated solve of the main scenario takes about 50 s. Results are therefore cached on disk
and reused.

- **Location:** `<output>/cache/<key>.json`, default `outputs/viewer/dla5-urban-n3/cache/<key>.json` (git-ignored, like all of `outputs/`).
- **Key:** SHA-256 over the instance, the building geometry, the full config (including the
  duration), the height overrides, **and a hash of the solver source files** (`planning.py`,
  `scp.py`, `solvers.py`, `verification.py`, `experiments.py`, `geometry.py`, `overhead.py`).
  The source fingerprint is computed at server startup; restart the server after editing
  solver code. Dependency versions are not in the key: clear the cache after upgrading
  numerical libraries.
- **What is stored:** only solves that finished (coordinated or the independent fallback). Failures
  are never cached. Files are written atomically (temp file then rename); a corrupt file is treated
  as a miss and re-solved.
- **Eviction:** the 16 most recently used entries are kept.
- **When it hits:** on server start (the viewer re-applies the saved height edits), and whenever
  you apply edits or a duration you have solved before. The status line then says
  *⚡ from cache* and the Verification panel says *Loaded from cache (originally solved in … s)*.
- **What it is not:** the CLI scripts (`solve_*.py`, `run_experiments.py`) do not use it, and a
  cache hit does not re-run verification: the stored result was verified when it was solved.
- **Not remembered across restarts:** a duration typed in the UI. A restart uses the config file's
  duration (240 s for `dla5-urban`, 150 s for `dla5-corridors`).
- **Other files:** `height-overrides.json` holds the last applied edits. `run/` holds the full
  artefacts (corridors, trajectories, metrics) of the most recent *fresh* solve; it is overwritten
  by the next one.

## HTTP interface

| Request | Purpose |
| :--- | :--- |
| `GET /api/status` | `status` (idle/running/complete/failed), `revision`, `error`, `elapsed_s` (polled once a second). |
| `GET /api/state` | Everything the page needs: buildings, meshes, config, overrides, result (with `cache` info). |
| `POST /api/solve` | `{"overrides": {...}, "duration_s": 60–600}`. 202 started (or complete, on a cache hit), 400 invalid, 409 a job is running, 403 foreign Origin. |

The server binds to 127.0.0.1 only, checks the `Origin` header on POST, caps the body at 128 kB,
and refuses edits to buildings that have a recorded height.

## Tests

- `tests/test_viewer.py`: real HTTP server and background solve; edits and validation; a repeated
  request answered from the cache; a restarted server restoring its edits from the cache; cache
  key sensitivity, corrupt-file handling and eviction.
- `tests/check_viewer_ui.cjs`: UI handlers against a DOM/canvas stub: selection, bulk edits,
  failure state, mode toggle, key results strip, telemetry, keyboard shortcuts, camera presets,
  cache label.

Not covered by automated tests: real WebGL rendering and real pointer events on the 3D scene.

---

## Showing the viewer in the viva

**The viewer is a demonstration of the results, not a new result.** Use it to make three ideas
visible: the hard constraint is violated by independent plans, SCP plus a delayed launch repairs it
at tiny cost, and the unknown-height assumption does not matter unless the buildings are very low. About four minutes; stop earlier if the
examiners redirect you.

### Before the viva (do this on the demo machine)

1. Use the final code. Editing any solver file invalidates the cache once.
2. Run `python scripts/viewer.py`, open the page and wait for *Coordinated flights optimized*
   (about 50 s the first time). Stop the server and start it again: the page must be ready in
   about a second and say *⚡ from cache*. **Do not skip this**: the cache is git-ignored, so a
   different laptop starts cold.
3. Warm one edit scenario, for example *Select all unknown* → *Set selected heights to* 40 →
   **Apply**, wait, then clear the edits and **Re-optimize**. Both are now instant (the cache holds
   16 results).
4. Check WebGL works in the browser you will use; make the window full-screen.
5. Have a fallback: the figures in `outputs/figures/` (especially 03, the separation over time),
   or `python scripts/solve_coordinated.py` in a terminal.

### During the viva

1. **Frame it (15 s).** "This is the same optimization, running live. The solver produces the
   trajectories and a separate continuous-time verifier checks them."
2. **Independent baseline first.** Select *Independent baseline*. Point at the red *Conflicts*
   tile, *closest pair 1.95 m / 10 m*, and the red ✕ in the scene. Drag the slider (or use the
   arrow keys) to **20.6 s**: the telemetry line *D1–D3 … TOO CLOSE* turns red. Say: "each drone is
   optimal on its own, but ‖pᵢ−pⱼ‖ ≥ 10 m couples them; this is the non-convex constraint."
3. **Switch to Coordinated (SCP).** The tile turns *Verified*, closest pair 10.00 m, drone 3
   gets 16 s more in its takeoff cell, J = 88.83 against the same-timing independent 88.80 (original timing: 89.12). Press Play at 8× and let it fly. Say: "SCP linearizes
   the separation constraint into halfspace cuts and re-solves a convex QP each iteration; the
   launch delay resolves the shared depot corridor. The price of realism is +0.025 %."
4. **Why so small?** Return to 20.6 s: D1–D3 is now at least 10 m. "The separation constraint is
   active only near the shared depot corridor, so almost the whole flight is unchanged."
5. **Corridors (optional, 30 s).** Toggle *Flight corridors*. "Each convex cell is a polytope, which
   is what makes each drone's problem a QP."
6. **Height edit (optional, only if pre-warmed).** *Select all unknown* → set height → **Apply**.
   The result is unchanged: "the tested 10, 20 and 30 m unknown-height settings all block the
   8 m flight floor with the 2 m clearance policy, so 10, 20 or 30 m give the identical problem." For a contrast, pre-warm a
   very low height (about 4 m, which the sweep reports as J 89 → 39 because the drones can then
   fly over them; **check this on your machine before relying on it**). If you did not pre-warm,
   either skip this or fill the ~50 s with the SCP explanation: 12 launch-delay candidates solved
   in parallel.

### What not to do live

- Do not change the flight duration (60–600 s): some durations are infeasible, and a cold solve is
  about 50 s.
- Do not run five drones in the viewer (the n5 config takes about 9 minutes).
- Do not claim the cache makes the solver fast. It only avoids repeating an identical solve.

### Likely questions about the viewer

**Q: Is the viewer a different model from the report's?** No. It calls the same
`run_coordinated_experiment` as `scripts/solve_coordinated.py`; the on-screen numbers are the
report's (J = 89.1246 independent, 88.8259 coordinated).

**Q: How do you know the picture is right and not just plotted?** The trajectories are checked in
continuous time between knots by the verifier, and the closest-pair numbers on screen come from
that report. The red ✕ marks come from the verifier's pairwise minima, not from the animation.

**Q: Can the cache show a stale answer?** The key contains the inputs, settings, edits,
and a solver source fingerprint captured at server startup. Restart after code edits
and clear the cache after dependency upgrades. Completed coordinated results or
independently feasible fallbacks are stored. A cache hit does not re-verify, so it trusts that
file; deleting `outputs/viewer/*/cache/` forces a fresh solve.

**Q: Why did the edit change nothing?** In the tested 10/20/30 m settings, unknown buildings block the 8 m flight floor
with the 2 m vertical margin, yielding the same guide paths and optimization problem. Only very low assumed heights (about 4 m) open overflight routes and
change the cost.

**Q: Why is a cold solve 50 s?** Mostly the launch-delay search: 12 candidate retimings, each an
SCP run, solved in parallel. The independent QPs take about 0.4 s.

A “launch delay” reports extra takeoff-cell allocation, not enforced stationary dwell.
All drones are active over the full horizon. The 50 s and 9 minute timings above are
historical examples; the December audit took about 80 s for the main coordinated run.
When selecting another config, pass `--output` too if you want separate persisted edits.
