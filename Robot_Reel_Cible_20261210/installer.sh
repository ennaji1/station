#!/usr/bin/env bash
set -euo pipefail
ROOT=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
PY=${PYTHON:-python3}
"$PY" -c 'import sys; assert (3,10)<=sys.version_info[:2]<(3,15), "Utiliser Python 3.10 a 3.14"'
"$PY" -m venv "$ROOT/.venv"
"$ROOT/.venv/bin/python" -m pip install --only-binary=:all: -r "$ROOT/requirements.txt"
exec "$ROOT/.venv/bin/python" "$ROOT/verifier_installation.py"
