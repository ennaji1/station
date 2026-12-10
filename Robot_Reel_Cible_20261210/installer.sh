#!/usr/bin/env bash
set -euo pipefail
ROOT=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
PY=${PYTHON:-python3}
"$PY" -c 'import sys; assert (3,10)<=sys.version_info[:2]<(3,13), "Utiliser Python 3.10, 3.11 ou 3.12"'
"$PY" -m venv "$ROOT/.venv"
"$ROOT/.venv/bin/python" -m pip install -r "$ROOT/requirements.txt"
exec "$ROOT/.venv/bin/python" "$ROOT/verifier_installation.py"
