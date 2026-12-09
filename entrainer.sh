#!/usr/bin/env bash
set -euo pipefail
ROOT=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
REMOTE=/tmp/apprentissage_bezier_camera_actualisee_20261209
CONTAINER=${CONTAINER:-ewslni_gpu}
docker exec "$CONTAINER" mkdir -p "$REMOTE"
docker cp "$ROOT/." "$CONTAINER:$REMOTE/" >/dev/null
STATUS=0
docker exec -e OPENBLAS_NUM_THREADS=1 "$CONTAINER" /opt/ewslni-rl/bin/python "$REMOTE/entrainer.py" "$@" || STATUS=$?
docker cp "$CONTAINER:$REMOTE/modeles/." "$ROOT/modeles/" >/dev/null
exit "$STATUS"
