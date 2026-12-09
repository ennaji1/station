#!/usr/bin/env bash
set -euo pipefail
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
ROOT=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
exec /home/soufiane/robot_ws/ArUco_Docking/.venv/bin/python "$ROOT/reel/lancer.py" "$@"
