#!/usr/bin/env bash
# Usage: d0_isolate.sh {116|118} NEW_DIRECTORY command [args...]
set -eo pipefail
umask 077
repo=$(cd "$(dirname "$0")/../.." && pwd)
case "$1" in
  116) msgs=$HOME/px4_ros2_ws/install ;;
  118) msgs=$HOME/px4_ros2_ws_v118/install ;;
  *) exit 2 ;;
esac
out=$(realpath -m "$2")
mkdir "$out"
shift 2
cd "$out"
exec env -i PATH=/usr/bin:/bin:/usr/sbin:/sbin HOME="$out" LANG=C.UTF-8 \
  ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=91 RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
  PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1 ROS_LOG_DIR="$out/ros_log" \
  PARENT_NET="$(readlink /proc/self/ns/net)" PARENT_IPC="$(readlink /proc/self/ns/ipc)" \
  PARENT_SHM="$(stat -c %d /dev/shm)" REPO="$repo" MSGS="$msgs" \
  MAKEFLAGS=-j5 CMAKE_BUILD_PARALLEL_LEVEL=5 unshare -Urnmi bash --noprofile --norc -ec '
    mount --make-rprivate /
    mount -t tmpfs -o nodev,nosuid,size=256M tmpfs /dev/shm
    ip link set lo up
    [[ $(ip -o link show | cut -d: -f2 | xargs) == lo && $(readlink /proc/self/ns/net) != "$PARENT_NET" &&
       $(readlink /proc/self/ns/ipc) != "$PARENT_IPC" && $(stat -c %d /dev/shm) != "$PARENT_SHM" ]] || exit 10
    { ip -br link; readlink /proc/self/ns/{net,ipc}; stat -c %d /dev/shm; } | tee isolation.log
    ulimit -c 0
    source /opt/ros/humble/setup.bash
    source "$MSGS/local_setup.bash"
    exec "$@"
  ' d0 "$@"
