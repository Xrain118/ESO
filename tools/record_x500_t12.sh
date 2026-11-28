#!/usr/bin/env bash
# Run one T12 flight in an isolated gz_x500 session with the T11 allocator telemetry.
set -eo pipefail
: "${ROS_DOMAIN_ID:?set the SITL domain}" "${GZ_PARTITION:?set its Gazebo partition}"
build=${1:?patched px4_sitl_default build directory}
case_name=${2:?fault case}
out=${3:?new evidence directory}
case "$case_name" in drop_position|reset_position|saturation|envelope|drop_thrust|drop_torque|actuator_limit|held_thrust_authority|limited) ;; *) exit 2;; esac
cd "$(dirname "$0")/.."
source /opt/ros/humble/setup.bash
source "${PX4_MSGS_SETUP:-$HOME/px4_ros2_ws/install/setup.bash}"
source install/setup.bash
mkdir -p "$(dirname "$out")"
mkdir "$out"
out=$(realpath "$out")
# One instance per isolated test. PX4 changes its working directory to its rootfs.
px4_pid=$(pgrep -fx "$(realpath "$build/bin/px4") .*" || pgrep -x px4)
[[ $px4_pid =~ ^[0-9]+$ ]]
log_root=${PX4_LOG_DIR:-/proc/$px4_pid/cwd/log}
touch "$out/log_start"

for name in SYS_AUTOSTART CA_AIRFRAME CA_ROTOR_COUNT CA_METHOD CA_PGM_PAIR COM_OF_LOSS_T COM_OBL_RC_ACT; do
  value=$("$build/bin/px4-param" show -q "$name")
  echo "$name $value" >> "$out/px4_params.txt"
done
grep -qx 'CA_PGM_PAIR 1' "$out/px4_params.txt"
for motor in 0 1 2 3; do
  for field in PX PY KM CT; do
    name="CA_ROTOR${motor}_$field"
    value=$("$build/bin/px4-param" show -q "$name")
    echo "$name $value" >> "$out/px4_params.txt"
  done
done
cp config/sitl_x500.yaml "$out/profile.yaml"
if [[ -n ${T12_STATUS_RATE_HZ:-} ]]; then
  status_rate=$(printf '%.6f' "$T12_STATUS_RATE_HZ")
  sed -i "s/status_rate_hz: 100.0/status_rate_hz: $status_rate/" "$out/profile.yaml"
  python3 tools/profile_hash.py "$out/profile.yaml" >/dev/null
fi
probe_fault=$case_name
if [[ $case_name == limited ]]; then
  probe_fault=sustained_clipping
  python3 - "$out/profile.yaml" <<'PYPROFILE'
import sys
from pathlib import Path
import yaml
sys.path.insert(0, "tools")
from profile_hash import rehash_profile_file
path = Path(sys.argv[1])
data = yaml.safe_load(path.read_text())
control = data["pregme_control"]["ros__parameters"]["full_control"]
control.update(thrust_limit=0.734, torque_limit=[0.002, 0.002, 0.003])
path.write_text(yaml.safe_dump(data))
rehash_profile_file(path, "sitl_x500_limited")
PYPROFILE
fi
extra=()
probe_extra=()
handover=${T12_HANDOVER_TEST:-normal}
if [[ $case_name == held_thrust_authority || $handover != normal ]]; then
  extra+=(-r /fmu/out/vehicle_land_detected:=/pregme_test/land)
  probe_extra+=(--admission-test --handover "$handover")
fi
if [[ $handover != normal ]]; then
  extra+=(-r /fmu/in/vehicle_command:=/pregme_test/land_request)
fi
if [[ $case_name != actuator_limit && $case_name != held_thrust_authority ]]; then
  extra+=(-r /fmu/out/vehicle_local_position:=/pregme_test/position
          -r /fmu/out/control_allocator_status:=/pregme_test/allocator)
fi
if [[ $case_name == drop_thrust ]]; then
  extra+=(-r /fmu/in/vehicle_thrust_setpoint:=/pregme_test/intended_thrust)
fi
if [[ $case_name == drop_torque ]]; then
  extra+=(-r /fmu/in/vehicle_torque_setpoint:=/pregme_test/intended_torque)
fi
install/pregme_control/lib/pregme_control/pregme_control_node --ros-args "${extra[@]}" --params-file "$out/profile.yaml" \
  >"$out/node.log" 2>&1 &
node=$!
topics=(/eso/pregme/full_pairing /pregme_test/land /pregme_test/land_request /eso/pregme/full_trace /eso/pregme/full_trace_v2 /eso/pregme/full_limits /clock /eso/pregme/status /eso/pregme/safety_event /pregme_test/allocator /pregme_test/position)
for topic in vehicle_thrust_setpoint vehicle_torque_setpoint offboard_control_mode vehicle_command; do
  topics+=("/fmu/in/$topic")
done
for topic in pregme_allocation actuator_motors control_allocator_status vehicle_control_mode vehicle_status_v1 vehicle_command_ack vehicle_land_detected \
  vehicle_thrust_setpoint vehicle_torque_setpoint vehicle_local_position vehicle_attitude vehicle_angular_velocity sensor_combined; do
  topics+=("/fmu/out/$topic")
done
if [[ $case_name == drop_thrust ]]; then topics+=(/pregme_test/intended_thrust); fi
if [[ $case_name == drop_torque ]]; then topics+=(/pregme_test/intended_torque); fi
ros2 bag record -o "$out/dds" "${topics[@]}" >"$out/recorder.log" 2>&1 &
bag=$!
finish() {
  kill -INT "$bag" 2>/dev/null || true
  wait "$bag" || true
  kill -TERM "$node" 2>/dev/null || true
  wait "$node" || true
}
trap finish EXIT
python3 tools/verify_sitl_x500.py "$probe_fault" "${probe_extra[@]}" --wait-for-recorder --param-cli "$build/bin/px4-param" --evidence "$out/flight.json" >"$out/probe.log" 2>&1

finish
trap - EXIT
# Disarm logging includes a short post-roll. Wait for the file descriptor to close.
python3 - "$log_root" "$out" "$px4_pid" <<'PYLOG'
import os
from pathlib import Path
import shutil
import sys
import time
sys.path.insert(0, "tools")
from package_x500_t13 import extract
root, out, pid = Path(sys.argv[1]), Path(sys.argv[2]), sys.argv[3]
stamp = (out / "log_start").stat().st_mtime_ns
for attempt in range(100):
    logs = [p.resolve() for p in root.rglob("*.ulg") if p.stat().st_mtime_ns >= stamp]
    opened = {os.path.realpath(fd) for fd in Path(f"/proc/{pid}/fd").glob("*")}
    if len(logs) == 1 and str(logs[0]) not in opened:
        shutil.copyfile(logs[0], out / "px4.ulg")
        extract(out, out / "px4.ulg")
        break
    time.sleep(.1)
else:
    raise RuntimeError(f"Expected one completed flight ULog in {root}: {logs}")
PYLOG
PYTHONNOUSERSITE=1 /usr/bin/python3 tools/analyze_x500_t12.py "$out" --require-recovery > "$out/replay.json"
