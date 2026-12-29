#!/bin/bash
# Static service launcher and on-board inspection. Preserve NOTIFY_SOCKET.
set -eo pipefail
cd -- "$(dirname -- "$0")/../.."
case "$1" in
  record)
    if [[ -z "$NOTIFY_SOCKET" || -z "$INVOCATION_ID" ]]; then
      echo "请通过 ./flight_start.sh 启动后台录包服务" >&2
      exit 64
    fi ;;
  preflight|status|check|recover) ;;
  *) exit 64 ;;
esac
export PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
# shellcheck disable=SC1091
source /home/cat/px4_ros2_ws_v118/install/local_setup.bash
# shellcheck disable=SC1091
source /home/cat/ESO-onboard-v118/install/local_setup.bash
export ROS_DOMAIN_ID=95 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
exec /usr/bin/python3 -B -m tools.flight_recorder "$@" --config config/flight_recorder.json
