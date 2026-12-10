#!/usr/bin/env bash
set -euo pipefail
ROOT=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
PY=${PYTHON:-"$ROOT/.venv/bin/python"}
exec "$PY" "$ROOT/reel/lancer.py" --depart-manuel "$@"
