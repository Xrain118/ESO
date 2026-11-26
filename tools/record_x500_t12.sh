#!/usr/bin/env bash
# Run one T12 flight in an isolated gz_x500 session with the T11 allocator telemetry.
set -eo pipefail
: "${ROS_DOMAIN_ID:?set the SITL domain}" "${GZ_PARTITION:?set its Gazebo partition}"
build=${1:?patched px4_sitl_default build directory}
case_name=${2:?fault case}
out=${3:?new evidence directory}
case "$case_name" in drop_position|reset_position|saturation|envelope|drop_thrust|actuator_limit|limited) ;; *) exit 2;; esac
cd "$(dirname "$0")/.."
source /opt/ros/humble/setup.bash
source "${PX4_MSGS_SETUP:-$HOME/px4_ros2_ws/install/setup.bash}"
source install/setup.bash
mkdir -p "$(dirname "$out")"
mkdir "$out"
out=$(realpath "$out")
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
probe_fault=$case_name
if [[ $case_name == limited ]]; then
  probe_fault=drop_position
  python3 - "$out/profile.yaml" <<'PYPROFILE'
import sys
from pathlib import Path
import yaml
path = Path(sys.argv[1])
data = yaml.safe_load(path.read_text())
control = data["pregme_control"]["ros__parameters"]["full_control"]
control.update(thrust_limit=0.734, torque_limit=[0.002, 0.002, 0.003])
path.write_text(yaml.safe_dump(data))
PYPROFILE
fi
extra=()
if [[ $case_name != actuator_limit ]]; then
  extra+=(-r /fmu/out/vehicle_local_position:=/pregme_test/position
          -r /fmu/out/control_allocator_status:=/pregme_test/allocator)
fi
if [[ $case_name == drop_thrust ]]; then
  extra+=(-r /fmu/in/vehicle_thrust_setpoint:=/pregme_test/intended_thrust)
fi
install/pregme_control/lib/pregme_control/pregme_control_node --ros-args "${extra[@]}" --params-file "$out/profile.yaml" \
  >"$out/node.log" 2>&1 &
node=$!
topics=(/clock /eso/pregme/status /eso/pregme/safety_event /pregme_test/allocator /pregme_test/position)
for topic in vehicle_thrust_setpoint vehicle_torque_setpoint offboard_control_mode vehicle_command; do
  topics+=("/fmu/in/$topic")
done
for topic in pregme_allocation actuator_motors control_allocator_status vehicle_control_mode vehicle_status_v1 \
  vehicle_thrust_setpoint vehicle_torque_setpoint vehicle_local_position vehicle_attitude vehicle_angular_velocity; do
  topics+=("/fmu/out/$topic")
done
if [[ $case_name == drop_thrust ]]; then topics+=(/pregme_test/intended_thrust); fi
ros2 bag record -o "$out/dds" "${topics[@]}" >"$out/recorder.log" 2>&1 &
bag=$!
finish() {
  kill -INT "$bag" 2>/dev/null || true
  wait "$bag" || true
  kill -TERM "$node" 2>/dev/null || true
  wait "$node" || true
}
trap finish EXIT
python3 tools/verify_sitl_x500.py "$probe_fault" --param-cli "$build/bin/px4-param" --evidence "$out/flight.json" >"$out/probe.log" 2>&1
