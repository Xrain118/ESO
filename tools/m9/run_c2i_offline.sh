#!/usr/bin/env bash
# Run the v1.18 read-only test in new user, network, mount, and IPC namespaces.
# Arguments: a separate colcon install prefix, history.json, a NEW output directory.
set -eo pipefail
[[ $# == 3 || ( $# == 4 && $4 == --c2j ) ]] || { echo "usage: bash $0 INSTALL HISTORY OUTPUT [--c2j]" >&2; exit 2; }
here=$(cd "$(dirname "$0")" && pwd)
install=$(realpath -e "$1")
history=$(realpath -e "$2")
out=$(realpath -m "$3")
msgs=$(realpath -e "$HOME/px4_ros2_ws_v118/install")
umask 077
mkdir "$out"
cd "$out"
exec env -i PATH=/usr/bin:/bin:/usr/sbin:/sbin HOME="$out" LANG=C.UTF-8 \
    C2J_MODE="${4:-}" ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=93 RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
    PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1 ROS_LOG_DIR="$out/ros_log" \
    PARENT_NET="$(readlink /proc/self/ns/net)" PARENT_SHM="$(stat -c %d /dev/shm)" \
    unshare -Urnmi bash --noprofile --norc -ec '
        mount --make-rprivate /
        mount -t tmpfs -o nodev,nosuid,size=256M tmpfs /dev/shm
        ip link set lo up
        source /opt/ros/humble/setup.bash
        source "$2/local_setup.bash"
        source "$3/local_setup.bash"
        (cd "$2/px4_msgs/share/px4_msgs/msg" &&
          sha256sum -c "$3/pregme_control/share/pregme_control/px4_inputs.sha256")
        exec python3 -B "$1/c2i_offline.py" "$3" "$4"
    ' c2i "$here" "$msgs" "$install" "$history"
