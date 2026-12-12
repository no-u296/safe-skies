# Data handling

All inputs needed to run the project are tracked in Git (about 22.2 MiB on disk, including the compressed route archive). Nothing
needs downloading to reproduce the results. Audited 13 December 2026.

## What is in the repository

| Path | Content |
| --- | --- |
| `raw/amazon/merged_route_data.json.gz` | 9,164 unique Amazon routes (training + evaluation), reproducible gzip |
| `raw/amazon/LICENSE-amazon-cc-by-nc-4.0.txt`, `AMAZON-README.txt` | Amazon's licence text and notice, shipped with the redistributed data |
| `raw/amazon/manifest.json` | Source file names, SHA-256 checksums, route counts, merged checksum |
| `raw/osm/dla5-expanded/` | Main-scenario OSM cache: 1,511 raw elements, query, retrieval metadata, SHA-256 |
| `raw/osm/dla5-n2-87ff14688b/` | Small-instance OSM cache: 65 raw elements, query, metadata |
| `processed/dla5-urban-n3/` | Main instance: 3 stops, 1,510 local-metre footprints, summary, candidate audit |
| `processed/dla5-urban-n5/` | Nested five-stop instance; same footprints and selection rule as N=3 |
| `processed/dla5-n2-87ff14688b/` | Small two-stop instance used by the overhead regression |

Removed as redundant after verifying every route against the merged archive:
`raw/amazon/route_data.json` and `raw/amazon/eval_route_data.json`
(78,972,162 and 37,777,768 bytes respectively). Generated runs under `../outputs/`
were also removed; the saved manual height override was preserved. Outputs are ignored
by Git except for `.gitkeep`. If you have the original splits,
`scripts/import_amazon.py` rebuilds the merged file and manifest. Plain-JSON
combined copies of the dataset are not tracked: they are 117–179 MB, above GitHub's
100 MB per-file limit, and carry the same content as the 17 MB gzip.

## Main instance (`dla5-urban-n3`)

OSM cache bbox (south, west, north, east): `33.932, -117.307, 33.952, -117.282`.
The 1,511 raw elements reconstruct into 1,510 footprints: 728 explicit heights,
591 levels × 3 m and 191 unknown. The cache SHA-256 is
`0fd6297767365cbde28acd1042acb76135a7eb5fcb1430a037b69231fbbc469c`
(retrieved 7 November 2026). An earlier retrieval on 5 November had a different
checksum with the same element count; Overpass is live, so a re-download can differ.

`scripts/prepare_corridor_instance.py` selects three real stops from route
`RouteID_168613ad-a0f2-45f8-92d4-3b49af746dfc`, 600–1,800 m from the depot, ranked
by direct footprint intersections with at least 150 m between stops. Source unknown
heights remain null. Default/manual heights are saved separately with modeled runs,
and explicit/levels-derived heights are protected in the editor. Surface pads are
free-ground/terrace assumptions. See [the project report](../PROJECT_REPORT.md).

## Instance IDs

The small-instance ID is `<station>-n<stops>-<10 hex>`, a hash of the instance content (route, stops,
depot, projection, bbox, selection settings). It deliberately excludes the source
file's location and checksum, so the same selection gets the same ID on any machine.
The small instance is `dla5-n2-87ff14688b`; the earlier documents' `dla5-n2-738bfaccc9`
was the same selection under a hash that included a local file path. The urban
instances instead use the explicit names `dla5-urban-n3` and `dla5-urban-n5`.

## Amazon routes

Source: the 2021 Amazon Last Mile Routing Research Challenge, from the registry at
<https://registry.opendata.aws/amazon-last-mile-challenges/>. We use only
`route_data.json` (training) and `eval_route_data.json` (evaluation). The package,
travel-time and sequence files are not needed.

| Split | Local route count | Published count |
| --- | ---: | ---: |
| Training | 6,112 | 6,112 |
| Evaluation | 3,052 | 3,072 |
| Combined | 9,164 | 9,184 |

The evaluation file contains 20 fewer routes than the published count; the cause
has not been established. The audit verified both original source splits route-by-route against the merged
archive before removing the redundant splits. Do not describe this copy as the complete 9,184 routes.
It is sufficient for small instances. Source NaN zone IDs are preserved in the
merged file; the pipeline does not use `zone_id`, and instance exports carry only
stop IDs and coordinates, so no NaN reaches them.

Read it with `json.load(gzip.open(path, "rt"))`. To rebuild it from the splits:

```bash
python scripts/import_amazon.py path/to/route_data.json path/to/eval_route_data.json
```

The importer validates the structure, rejects overlapping route IDs, writes a
byte-reproducible gzip (fixed mtime) and a manifest with checksums and file names
(no absolute local paths). Add `--link` to symlink instead of copying the splits.

## OpenStreetMap buildings

Each cache is the raw Overpass response for `nwr["building"](bbox); out body geom;`
with its query, endpoint, retrieval time and SHA-256. Preparation scripts verify the
checksum and reject responses with an error remark. To fetch a new area:

```bash
python scripts/fetch_osm.py --bbox SOUTH WEST NORTH EAST --output data/raw/osm/<name>
```

The downloader tries `overpass-api.de`, then `overpass.private.coffee`, with retries,
and rejects incomplete responses. `Errno 101: Network is unreachable` is a
connectivity failure that fallback cannot fix; rerun when the network works.
Use a small box to avoid timeouts. The earlier sample LA area
(`34.088 -118.295 34.103 -118.276`) is optional and unused by the main scenario;
`prepare_instance.py` previews it if cached at `raw/osm/sample-la/`.

Heights use an explicit valid tag first, then positive `building:levels` × 3 m;
otherwise the height stays null in the data. Scenario configs and manual overrides
supply a modeled height for unknown buildings, flagged as an assumption.

## Provenance rules

Real instances and their accompanying manifests record source checksums, route and stop IDs, source URLs,
the query/bounding box, retrieval date, coordinate transform, height-source counts
and the missing-height policy. Raw OSM responses are preserved so experiments do not
depend on live API availability. Derived geometry is in local metres and is not
WGS84 GeoJSON. Small synthetic fixtures for tests live in the test files.

## Licensing and attribution

- OpenStreetMap: ODbL, <https://www.openstreetmap.org/copyright>. Keep
  `© OpenStreetMap contributors` in map views and exported figures. Redistributed database extracts also retain the ODbL licensing obligations; attribution
  alone does not replace the licence terms.
- Amazon challenge data: CC BY-NC 4.0, so **attribution and non-commercial use only**.
  Merchan et al. (2022), *2021 Amazon Last Mile Routing Research Challenge: Data Set*,
  Transportation Science, <https://doi.org/10.1287/trsc.2022.1173>.

The coordinates come from historical truck deliveries with privacy obfuscation. We
reuse locations to build an optimization experiment; they are not evidence of real
drone operations or validated landing sites.
