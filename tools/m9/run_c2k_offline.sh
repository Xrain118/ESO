#!/usr/bin/env bash
# Run one isolated recorder fixture or replay one window. No real-domain option.
set -eo pipefail
umask 077
[[ $# == 4 && ( $1 == fixture || $1 == replay ) ]] || {
  echo "usage: $0 fixture INSTALL RECORDER NEW_OUT | replay INSTALL WINDOW NEW_OUT" >&2; exit 2;
}
here=$(cd "$(dirname "$0")" && pwd)
install=$(realpath -e "$2")
msgs=$(realpath -e "$HOME/px4_ros2_ws_v118/install")
input=$(realpath -e "$3")
out=$(realpath -m "$4")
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
    exec python3 -B "$1/c2k_$4.py" "$5" "$3"
  ' c2k "$here" "$msgs" "$install" "$1" "$input"
