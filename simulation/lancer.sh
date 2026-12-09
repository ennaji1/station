#!/usr/bin/env bash
set -euo pipefail
ROOT=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
REMOTE=/tmp/apprentissage_bezier_camera_actualisee_20261209
CONTAINER=${CONTAINER:-ewslni_gpu}
docker exec "$CONTAINER" mkdir -p "$REMOTE"
docker cp "$ROOT/." "$CONTAINER:$REMOTE/" >/dev/null
if ! docker exec "$CONTAINER" pgrep -f '^gzserver .*apprentissage_bezier_camera_actualisee_20261209/simulation/plateforme.world' >/dev/null; then
 docker exec -d -e DISPLAY="${DISPLAY:-:0}" -e LIBGL_ALWAYS_SOFTWARE=1 -e ALSOFT_DRIVERS=null -e ROS_DOMAIN_ID=87 -e ROS_LOCALHOST_ONLY=1 -e GAZEBO_MASTER_URI=http://127.0.0.1:11487 "$CONTAINER" bash -lc 'source /opt/ros/humble/setup.bash; source /usr/share/gazebo/setup.sh; exec gzserver --lockstep /tmp/apprentissage_bezier_camera_actualisee_20261209/simulation/plateforme.world -slibgazebo_ros_init.so -slibgazebo_ros_factory.so >/tmp/apprentissage_bezier_camera_actualisee_20261209/simulation/gazebo.log 2>&1'
fi
STATUS=0
docker exec -e ROS_DOMAIN_ID=87 -e ROS_LOCALHOST_ONLY=1 -e GAZEBO_MASTER_URI=http://127.0.0.1:11487 -e OPENBLAS_NUM_THREADS=1 "$CONTAINER" bash -lc 'source /opt/ros/humble/setup.bash; exec python3 /tmp/apprentissage_bezier_camera_actualisee_20261209/simulation/executer.py "$@"' bash "$@" || STATUS=$?
docker cp "$CONTAINER:$REMOTE/donnees/." "$ROOT/donnees/" >/dev/null
exit "$STATUS"
