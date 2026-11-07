#!/usr/bin/env bash
# Run from any directory: bash /path/to/clear-skies/scripts/setup.sh
set -euo pipefail

cd "$(dirname "${BASH_SOURCE[0]}")/.."
if [ ! -x .venv/bin/python ]; then
    python3 -m venv .venv  # Python 3.11 or newer (tested on 3.14)
fi

.venv/bin/python -m pip install -e '.[dev,viz]'
.venv/bin/python -m pip check
.venv/bin/python scripts/check_environment.py
.venv/bin/ruff check .
.venv/bin/python -m pip freeze > .venv/installed-versions.txt
echo 'Libraries installed and solver checks passed.'
echo 'Datasets are tracked in Git under data/; no download is needed.'
echo 'Activate with: source .venv/bin/activate'
