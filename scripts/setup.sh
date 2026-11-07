#!/usr/bin/env bash
# Run from any directory: bash /path/to/clear-skies/scripts/setup.sh
set -euo pipefail

cd "$(dirname "${BASH_SOURCE[0]}")/.."
if [ ! -x .venv/bin/python ]; then
    python3 -m venv .venv
fi

.venv/bin/python -m pip install -e '.[dev,viz]'
.venv/bin/python -m pip check
.venv/bin/python scripts/check_environment.py
.venv/bin/ruff check .
.venv/bin/python -m pip freeze > .venv/installed-versions.txt
if [ ! -f data/raw/osm/sample-la/buildings.json ]; then
    # Master's example area; final experiment selection comes later.
    .venv/bin/python scripts/fetch_osm.py --bbox 34.088 -118.295 34.103 -118.276
fi
echo 'Libraries installed and solver checks passed.'
echo 'Sample OSM buildings cached under data/raw/osm/sample-la/.'
echo 'Activate with: source .venv/bin/activate'
