#!/usr/bin/env bash
# Reproduce every result in one go and log it. Usage:
#   bash scripts/run_all.sh            # checks, easy + hard problem, method comparison, sweeps
#   bash scripts/run_all.sh --with-n5  # also build the N=5 instance and run the N=5 case
# Takes roughly 15-30 minutes (gradient descent and the sweeps dominate).
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
if [ -f .venv/bin/activate ]; then source .venv/bin/activate; fi
mkdir -p outputs/logs
exec > >(tee outputs/logs/run_all.log) 2>&1

echo "== environment, lint, tests"
python scripts/check_environment.py
ruff check .
python -m pytest -q
node tests/check_viewer_ui.cjs

echo "== easy problem (independent QPs) and hard problem (SCP)"
python scripts/solve_corridors.py
python scripts/solve_coordinated.py

echo "== course-method comparison (barrier + Newton / gradient descent)"
python scripts/compare_easy_methods.py --write-doc docs/phase5-results.md

echo "== experiments"
if [ "${1:-}" = "--with-n5" ]; then
    python scripts/prepare_corridor_instance.py --n 5
    python scripts/run_experiments.py --include-n5
else
    python scripts/run_experiments.py
fi
echo "Done. Results: outputs/ and docs/phase5-results.md; log: outputs/logs/run_all.log"
