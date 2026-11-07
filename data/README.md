# Data handling

## Current main instance — 5 November 2026

Expanded DLA5 cache: `raw/osm/dla5-expanded/`, with original query, retrieval
metadata and checksum. There are 1,511 raw elements / 1,510 footprints:
728 explicit heights, 591 levels × 3 m and 191 unknown. SHA-256:
`a6450be2a72f9ab95463d7538ee13d47c09b818d33baa1b92e5bb6bfd9107c36`.
`scripts/prepare_corridor_instance.py` selects three real same-route stops,
600–1,800 m away, ranked by direct footprint intersections with minimum 150 m
spacing. Inputs and candidate audit are under `processed/dla5-urban-n3/`.
Source unknown heights remain null. Default/manual heights are saved separately
with modeled runs; explicit/levels-derived heights are protected in the editor.
Surface pads are free-ground/terrace assumptions. See `../docs/phase3-status.md`
for current reproduction commands and measured results. Earlier notes below
describe historical data preparation.

The existing Amazon route files were found in
`/mnt/New_Volume/courses/opti/project/` and imported into `raw/amazon/` on
31 October 2026. After disk space was cleared, the initial source links were
replaced with independent copies. A compressed merged copy
(`merged_route_data.json.gz`) and SHA-256 manifest are also present locally.

| Split | Local route count | Published count |
| --- | ---: | ---: |
| Training | 6,112 | 6,112 |
| Evaluation | 3,052 | 3,072 |
| Combined | 9,164 | 9,184 |

The evaluation file contains 20 fewer routes than the published count; the cause
has not been established. Do not describe this local copy as the complete 9,184
routes. It is sufficient to start small-instance work; recover/verify the missing
records later if the full dataset is needed. Existing source NaN zone IDs are
preserved in the merged raw file and will need normalization for strict JSON
instance exports.

To repeat the import from the original local files:

```bash
python scripts/import_amazon.py \
  /mnt/New_Volume/courses/opti/project/route_data.json \
  /mnt/New_Volume/courses/opti/project/eval_route_data.json
```

Optionally use `--link` on a machine with limited space. Read the
compressed merged file with `json.load(gzip.open(path, "rt"))` in Python.

Sample OSM data has been downloaded and checksum-verified in `raw/osm/sample-la/`.
It contains 4,504 raw elements (3 nodes, 4,440 ways, 61 relations); these are not
yet reconstructed or deduplicated building polygons. The final experiment still
needs a bounding box matched to the selected depot/stops. Download only that
area, rather than a whole city/country extract.
The master's example LA area can be fetched as a setup sample (it does not select
the final experiment):

```bash
python scripts/fetch_osm.py --bbox 34.088 -118.295 34.103 -118.276
```

For the real instance, substitute the depot/stop bounding box plus a margin.

## Phase 1 preparation

`scripts/prepare_instance.py` now shortlists actual routes and prepares a proposed
DLA5 two-stop instance. It reconstructs sample polygons, measures height coverage,
and produces separate location/building previews. The sample cache does not
cover the DLA5 instance; a matching query has been prepared. Run
`.venv/bin/python scripts/prepare_instance.py --download` to fetch that area and
regenerate the combined preview. See `docs/phase1-status.md` for measured results.

Height handling currently uses a valid explicit height first, then positive
levels multiplied by the documented 3 m assumption; otherwise the height remains
null. No assumed default height or safety ceiling is silently introduced.

If downloading fails, the downloader now retries sequentially and falls back
from `overpass-api.de` to `overpass.private.coffee`, both global instances listed
at https://wiki.openstreetmap.org/wiki/Overpass_API. It rejects incomplete error
responses and records the successful endpoint. `Errno 101: Network is unreachable`
is a connectivity/routing failure; fallback cannot fix a disconnected machine.
Rerun the same `prepare_instance.py --download` command after reconnecting.

## Local storage

- `raw/amazon/`: original route JSON files or the existing merged file.
- `raw/osm/`: cached Overpass JSON, query text, and retrieval metadata.
- `processed/<instance_id>/`: selected stops, local-coordinate building geometry,
  corridor definitions, CRS, configuration, and provenance.
- `../outputs/<run_id>/`: trajectories, verification, convergence, and plots.

These directories are ignored by Git except for placeholders. Small synthetic
test fixtures will be tracked under `tests/fixtures/`. Do not commit raw datasets
or derived real-data samples until their redistribution requirements are checked.

Every real instance should identify source files and SHA-256 checksums, route and
stop IDs, source URLs, query/bounding box, retrieval date, coordinate transform,
height-source counts, missing-height policy, and preprocessing version. Preserve
raw OSM responses so experiments do not depend on live API availability.

## Sources

- OpenStreetMap: https://www.openstreetmap.org/copyright (ODbL; include
  `© OpenStreetMap contributors` in map views and exported figures).
- Amazon challenge registry: https://registry.opendata.aws/amazon-last-mile-challenges/
  (CC BY-NC 4.0).
- Merchan et al. (2022), *2021 Amazon Last Mile Routing Research Challenge:
  Data Set*: https://doi.org/10.1287/trsc.2022.1173.

The coordinate data comes from historical truck deliveries with privacy
obfuscation. We reuse locations to construct an optimization experiment; they
are not evidence of real drone operations or validated landing sites.
