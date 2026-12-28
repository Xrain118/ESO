#!/usr/bin/env bash
# One deterministic offline run. Never opens a device. No provision for a live domain.
set -eo pipefail
umask 077
test "$#" = 3
here=$(cd "$(dirname "$0")" && pwd)
install=$(realpath -e "$1")
msgs=$(realpath -e "$HOME/px4_ros2_ws_v118/install")
input=$(realpath -e "$2")
out=$(realpath -m "$3")
test "$(sha256sum "$install/../c2k_instrumented.cpp" | cut -d' ' -f1)" = e2210485fc716c12e72b06405c05c05c94969be8d3b449b8ba37b6ed6f18ce8c
mkdir "$out"
cd "$out"
exec env -i PATH=/usr/bin:/bin:/usr/sbin:/sbin HOME="$out" LANG=C.UTF-8 \
  ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=93 RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
  PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1 ROS_LOG_DIR="$out/log" \
  PARENT_NET="$(readlink /proc/self/ns/net)" PARENT_IPC="$(readlink /proc/self/ns/ipc)" \
  PARENT_SHM="$(stat -c %d /dev/shm)" unshare -Urnmi bash --noprofile --norc -ec '
    mount --make-rprivate /
    mount -t tmpfs -o nodev,nosuid,size=256M tmpfs /dev/shm
    ip link set lo up
    source /opt/ros/humble/setup.bash
    source "$2/local_setup.bash"
    source "$3/local_setup.bash"
    (cd "$2/px4_msgs/share/px4_msgs/msg" &&
     sha256sum -c "$3/pregme_control/share/pregme_control/px4_inputs.sha256")
    exec python3 -B "$1/protection.py" "$3/../c2k_replay" "$4"
  ' isolated "$here" "$msgs" "$install" "$input"
