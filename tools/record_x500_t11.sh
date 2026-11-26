#!/usr/bin/env bash
# Run in an isolated, already running patched gz_x500 SITL with a /clock bridge.
set -eo pipefail
: "${ROS_DOMAIN_ID:?set to the isolated SITL domain}" "${GZ_PARTITION:?set to its Gazebo partition}"
build=${1:?path to patched PX4 SITL build}
out=${2:?new evidence directory}
case_name=${3:-nominal}
cd "$(dirname "$0")/.."
source /opt/ros/humble/setup.bash
source "${PX4_MSGS_SETUP:-$HOME/px4_ros2_ws/install/setup.bash}"
source install/setup.bash
mkdir -p "$(dirname "$out")"
mkdir "$out"
out=$(realpath "$out")
profile=config/bounded_x500.yaml
args=()
case "$case_name" in
  nominal) ;;
  mass_bias)
    # Deliberately overestimate vehicle mass by 5%; give the test fixture its own digest.
    python3 - "$profile" "$out/mass_bias.yaml" <<'PY'
import hashlib, json, sys, yaml
from pathlib import Path
cfg = yaml.safe_load(Path(sys.argv[1]).read_text())
params = cfg["pregme_control"]["ros__parameters"]
f = params["fixture"]
f["body_mass_kg"] *= 1.05
f["id"] = "t11_x500_mass_bias"
del f["parameter_set_sha256"], f["watermark"]
digest = hashlib.sha256(json.dumps(params,sort_keys=True,separators=(",",":")).encode()).hexdigest()
f.update(parameter_set_sha256=digest,watermark=f"FIXTURE:{f['id']}:{digest[:12]}")
Path(sys.argv[2]).write_text(yaml.safe_dump(cfg))
PY
    profile="$out/mass_bias.yaml"
    args+=(--bias-only) ;;
  *) exit 2 ;;
esac
install/pregme_control/lib/pregme_control/pregme_control_node --ros-args --params-file "$profile" \
  -r /fmu/out/vehicle_local_position:=/pregme_test/position \
  -r /fmu/out/vehicle_angular_velocity:=/pregme_test/rates \
  -r /fmu/in/pregme_correction:=/pregme_test/request >"$out/node.log" 2>&1 &
node=$!
ros2 bag record -o "$out/dds" /clock /eso/pregme/status /eso/pregme/safety_event \
  /fmu/in/pregme_correction /fmu/out/pregme_allocation /fmu/out/control_allocator_status \
  /fmu/out/actuator_motors /fmu/out/rate_ctrl_status /fmu/out/vehicle_control_mode \
  /fmu/out/vehicle_local_position /fmu/out/vehicle_angular_velocity /fmu/out/vehicle_status_v1 \
  /fmu/out/vehicle_thrust_setpoint /fmu/out/vehicle_torque_setpoint >"$out/rosbag.log" 2>&1 &
bag=$!
finish() {
  kill -INT "$bag" 2>/dev/null || true
  wait "$bag" || true
  kill -TERM "$node" 2>/dev/null || true
  wait "$node" || true
}
trap finish EXIT
python3 tools/verify_bounded_x500.py --output "$out/metrics.json" --param-cli "$build/bin/px4-param" "${args[@]}" | tee "$out/capture.log"
