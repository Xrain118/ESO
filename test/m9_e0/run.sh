#!/usr/bin/env bash
# shellcheck disable=SC1090,SC1091
# Never open the hardware or create a node in the host network namespace.
set -eo pipefail
cd "$(dirname "$0")/../.."
[[ $# -ge 2 && $# -le 4 ]] || { echo "usage: $0 {bag|sample|stress|dds} NEW_DIR [seconds [rate_factor]]" >&2; exit 2; }
case "$1" in
    dds|bag|sample|stress) ;;
    *) exit 2 ;;
esac
umask 077
out=$(realpath -m "$2")
mkdir -p "$(dirname "$out")"
mkdir "$out"
px4=$(realpath -e "${PX4_INSTALL:-$HOME/px4_ros2_ws_v118/install}")
eso=$(realpath -e "${ESO_INSTALL:-$PWD/install}/eso_interfaces/share/eso_interfaces")
if [[ "$1" == dds ]]; then
    # Like C2-J, isolate both discovery transports, including shared memory.
    # shellcheck disable=SC2016 # expanded in the child shell
    exec env -i PATH=/usr/bin:/bin:/usr/sbin:/sbin HOME="$out" LANG=C.UTF-8 \
        ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=93 RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
        PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1 ROS_LOG_DIR="$out/ros_log" \
        PARENT_NET="$(readlink /proc/self/ns/net)" PARENT_SHM="$(stat -c %d /dev/shm)" \
        unshare -Urnmi bash --noprofile --norc -ec '
            mount --make-rprivate /
            mount -t tmpfs -o nodev,nosuid,size=256M tmpfs /dev/shm
            mount -t sysfs sysfs /sys
            ip link set lo up
            source /opt/ros/humble/setup.bash
            source "$2/local_setup.bash"
            source "$3/local_setup.bash"
            export PYTHONPATH="$PWD:$4:$PYTHONPATH"
            exec python3 -B test/m9_e0/dds.py "$1"
        ' e0 "$out" "$px4" "$eso" "${E0_SSH_LIB:-}"
fi

# No ROS node in these tests. The serializer only loads generated type support.
source /opt/ros/humble/setup.bash
source "$px4/local_setup.bash"
source "$eso/local_setup.bash"
export PYTHONPATH="$PWD:$PYTHONPATH" PYTHONDONTWRITEBYTECODE=1
if [[ "$1" == stress ]]; then
    python3 -B test/m9_e0/capture.py off "$out" "${3:-60}" "${4:-1}"
    python3 -B test/m9_e0/capture.py on "$out" "${3:-60}" "${4:-1}"
else
    python3 -B test/m9_e0/capture.py sample "$out" 32 1
fi
session=$(cat "$out/session.txt")
python3 -B -m tools.flight_recorder check "$session"
if [[ "$1" == sample ]]; then
    python3 -B -m tools.m9_e0 "$session" --out "$out/report" \
        --ulog "$out/synthetic.ulg" --params "$out/synthetic.params" --notes "$out/synthetic.json"
    python3 -B test/m9_e0/verify.py "$out/report"
fi
