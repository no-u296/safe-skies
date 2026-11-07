# Phase 1: data inspection and proposed instance

**7 November 2026:** the instance ID is now `dla5-n2-87ff14688b` (a content hash that no longer
includes the source file's local path; the same selection was `dla5-n2-738bfaccc9` earlier). All
data is tracked in Git and the measurements below were reproduced on a fresh checkout.

**5 November 2026:** see `phase3-status.md` for the new 1,510-building,
three-stop main scenario, surface flights and live height editor. This file
retains the original small-instance audit.

**Implementation continuation (3 November 2026):** the endpoint/height choices
below have now been made explicit as a demonstration scenario in
`configs/dla5-overhead.json`. Phase 1 source heights are unchanged; missing
values remain null. The overhead model and independent QPs are implemented,
with verification and offline playback. Read `phase2-status.md` for the current
handoff; the original handoff below records the state before that work.

Updated 3 November 2026. Matching-area OSM data is downloaded and inspected.
Endpoint and height modeling decisions remain open; no trajectory is optimized.

## Proposed delivery instance

The default script inspects all local routes with station-code prefix `DLA`.
For each route, it chooses two distinct dropoff coordinates at least 100 m from
the depot, sorted by projected metric distance with stop-ID tie-breaking. It
ranks route candidates by the farthest selected distance, then the sum of the
distances, then route ID. Repeated identical depot/stop scenarios are removed
from the shortlist. The 100 m exclusion and 250 m map margin are configurable
data-selection assumptions, not sourced drone performance specifications.

| Field | Proposed value |
| --- | --- |
| Instance ID | `dla5-n2-87ff14688b` |
| Station | DLA5 |
| Route | `RouteID_168613ad-a0f2-45f8-92d4-3b49af746dfc` |
| Drone/stop count | 2 |
| Selected depot-to-stop distances | 299.76 m and 335.22 m |
| Coordinate system | UTM zone 11N, EPSG:32611, translated to depot origin |
| Padded OSM bbox (south, west, north, east) | 33.9356037145, -117.3001019714, 33.9426715230, -117.2921343251 |

The source is the verified 9,164-route local merge (`data/raw/amazon/merged_route_data.json.gz`). This is a provisional
small-instance choice; endpoints, launch policy, height assumptions, physical
limits, horizon, separation, and corridors still need agreement before solving.

## Cached geometry sample

The optional setup sample near central LA (`raw/osm/sample-la/`, no longer fetched by
`setup.sh` and not tracked) is geographically separate from DLA5. It is processed
independently and is never overlaid on the proposed delivery instance. The counts below
describe that earlier sample; fetch it with the command in `data/README.md` to reproduce them.

| Measurement | Result |
| --- | ---: |
| Raw OSM elements | 4,504 |
| Reconstructed polygon/multipolygon features | 4,501 |
| Footprints with usable height tag | 4,410 |
| Heights from levels × assumed 3 m | 13 |
| Unknown heights, kept null | 78 |
| Geometry repairs | 0 |
| Point-only building records, excluded and reported | 3 |

Relations are reconstructed from member segments with inner courtyard holes.
Incomplete rings are rejected and reported; member ways already represented by
a successfully assembled relation are suppressed if they occur separately.
These counts describe the sample cache, not the DLA5 area or general OSM coverage.
Derived geometry is in local metres and is labeled accordingly, rather than
being represented as ordinary WGS84 GeoJSON.

## Reproduce and finish the instance

From the repository root:

```bash
.venv/bin/python scripts/prepare_instance.py
.venv/bin/python -m pytest -q
```

This writes the proposed instance under `data/processed/<instance_id>/`, a
shortlist and offline HTML/PNG location previews under
`outputs/phase1/<instance_id>/`, and separate sample-building previews under
`outputs/phase1/osm-sample-la.*`. Dashed depot-to-stop lines are reference geometry,
not collision-free flight trajectories. Generated data and plots remain ignored
by Git and can be reproduced from the cached inputs.

To download the matching building area and regenerate the combined preview:

```bash
.venv/bin/python scripts/prepare_instance.py --download
```

The script validates the cache checksum and bbox coverage before using it. Once
matching buildings are present, it reports whether endpoints overlap footprints.
Until then, the delivery-location preview explicitly says building data pending.

## Validation and remaining work

Eleven offline tests passed at this phase (30 tests across the project now): metric coordinates and inverse transform; duplicate-stop
handling; repeatable instance IDs; height units/invalid tags; unknown heights;
segmented multipolygons with holes and member deduplication; open-way rejection;
Overpass fallback after network failure; incomplete-response rejection.
Ruff passes. Both PNG previews have been visually inspected.


## Handoff — 3 November 2026

The matching DLA5 download succeeded. Verified from the local processed
`summary.json` and `instance.json` (not just the screenshot):

| Measurement | Result |
| --- | --- |
| Instance | `dla5-n2-87ff14688b` |
| OSM elements / footprints | 65 / 64 |
| Matching area coverage | true |
| Explicit heights / unknown heights | 27 / 37 |
| Levels tags / invalid height tags / repairs | 0 / 0 / 0 |
| Excluded point-only building | `node/5292754078` |
| Depot overlap | `way/547791516` |
| Stop 1 / Stop 2 overlaps | none / none |
| OSM SHA-256 (retrieved 7 Nov 2026) | `ced92521ff8a0099b5ecf751bbd1ff28d3bd3364f06cce48b69d59dd666e87e2` |

Unknown heights remain null. The previous download failure is resolved; no
repeat download is needed unless the cache is missing or invalid. The LA sample
is separate and its height coverage must not be substituted for DLA5 coverage.

Historical handoff (superseded by `phase3-status.md`): read `master.md`, `docs/implementation-plan.md`, this status file,
and `data/processed/dla5-n2-87ff14688b/{summary,instance}.json`. Start Phase 2
preparation by inspecting the depot building height/geometry, defining hover
endpoints and separated launch positions, and choosing an explicit scenario
policy for the 37 unknown heights. The depot is inside a mapped footprint;
do not assume ground-level free space. Set altitude, physical limits, horizon,
discretization, separation and margins in a scenario config before constructing
a convex overhead corridor and implementing the independent QP. These values
remain undecided. Continue with SCP, independent verification and visualization
after the independent solver. No trajectory solver has been implemented yet.


For current setup and the GitHub workflow, see the [README](../README.md).
