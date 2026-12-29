"""Fixed v1.18 wire contract. No topic name or type is configurable at run time."""

from pathlib import Path
from hashlib import sha256

# name : type, planning rate (not a completeness guarantee), age ceiling in ms
PX4 = {
    "vehicle_local_position_v1": ("VehicleLocalPosition", 50, 200),
    "vehicle_attitude": ("VehicleAttitude", 50, 200),
    "vehicle_angular_velocity": ("VehicleAngularVelocity", 100, 200),
    "vehicle_status_v4": ("VehicleStatus", 2, 750),
    "control_allocator_status": ("ControlAllocatorStatus", 50, 250),
    "vehicle_local_position_setpoint": ("VehicleLocalPositionSetpoint", 50, 200),
    "vehicle_thrust_setpoint": ("VehicleThrustSetpoint", 100, 200),
    "vehicle_torque_setpoint": ("VehicleTorqueSetpoint", 100, 200),
    "timesync_status": ("TimesyncStatus", 1, 250),
    "manual_control_setpoint": ("ManualControlSetpoint", 25, None),
    "vehicle_land_detected": ("VehicleLandDetected", 5, None),
    "battery_status_v1": ("BatteryStatus", 1, None),
    "vehicle_control_mode": ("VehicleControlMode", 50, None),
    "vehicle_global_position": ("VehicleGlobalPosition", 50, None),
    "vehicle_gps_position": ("SensorGps", None, None),
    "estimator_status_flags": ("EstimatorStatusFlags", 5, None),
    "failsafe_flags": ("FailsafeFlags", 5, None),
    "sensor_combined": ("SensorCombined", None, None),
    "input_rc": ("InputRc", 10, None),
}
STATUS = "/eso/pregme/status"
EVENT = "/eso/pregme/safety_event"
TOPICS = {"/fmu/out/" + k: "px4_msgs/msg/" + v[0] for k, v in PX4.items()}
TOPICS.update({STATUS: "eso_interfaces/msg/PregmeStatus", EVENT: "eso_interfaces/msg/SafetyEvent"})
CORE = tuple(n for n in TOPICS if n.startswith("/fmu/") and PX4[n.split("/")[-1]][2]) + (
    STATUS,
    EVENT,
)
SAMPLED = {
    "VehicleLocalPosition",
    "VehicleAttitude",
    "VehicleAngularVelocity",
    "VehicleThrustSetpoint",
    "VehicleTorqueSetpoint",
}


def definitions():
    from ament_index_python.packages import get_package_share_directory

    files = {}
    for kind in TOPICS.values():
        pkg, rel = kind.split("/", 1)
        data = (Path(get_package_share_directory(pkg)) / (rel + ".msg")).read_bytes()
        if sha256(data).hexdigest() != HASHES[kind.split("/")[-1]]:
            raise ValueError("消息定义与 M9-E0 基线不符 " + kind)
        files[kind] = data
    return files


def classes():
    from rosidl_runtime_py.utilities import get_message

    types = {n: get_message(k) for n, k in TOPICS.items()}
    for name, cls in types.items():
        version = getattr(cls, "MESSAGE_VERSION", 0)
        if version and not name.endswith(f"_v{version}"):
            raise ValueError(f"消息版本不符 {name} v{version}")
    return types


# SHA-256 of exact Humble .msg sources, also archived with each session.
HASHES = {
    "VehicleLocalPosition": "4a24c882529ffaa71d834f0ef75e9cbacbe179db72b9227a13bca35205ccdd53",
    "VehicleAttitude": "d23f153b574daad31f21f767bc6e2781bcd486bb9e56c605b8b6fd10814b1c74",
    "VehicleAngularVelocity": "4d713992ec958004629e5c8cbb5e83df2824c6df06e4cb4b06b3e0e3127bb3bf",
    "VehicleStatus": "35984922aa55b55caae393a907ecd1e42a31a2fb94c0cb09a0846d97d69d3e79",
    "ControlAllocatorStatus": "1baa481732e819a702952317dc7bb0b5f69380298e4aee9169626cafe82274a4",
    "VehicleLocalPositionSetpoint": "b27bb0f8769901c5b6f2c97d1de68658f0728a64aa105c51237c5cd9d84c447d",
    "VehicleThrustSetpoint": "ad5c599e1ea5a90ea60054ff2c5034d716533e5f5ff00b6dbc741f9f2c9a1eee",
    "VehicleTorqueSetpoint": "78ea10ffdc7bf8932b186785a80fb1db0a1966c0f90656e9a64027084e2b74ca",
    "TimesyncStatus": "244e915343f678a7a9895002d2f36983bfd4494a2a9167db70b01e2dc5a5566c",
    "ManualControlSetpoint": "25f93226aad599788c814a1f57ccccb36aedf6934557f7a7c0e1ae9386c963cd",
    "VehicleLandDetected": "479ef4ed2bdf80acd4fe1d5cca988ee3dfe49e703494339eb7b62a01f00632f8",
    "BatteryStatus": "cef0162b77d9c9e61c33c0e6214bdda050cdbb7dbae4f61c103b2592e3799f23",
    "VehicleControlMode": "621df1162bf1578157523cd57335c55b9f49a86574ee8dc4b31a1e7abf3b4e87",
    "VehicleGlobalPosition": "15cfd19bba7dd5c0d26577900c8123a151ea3cc86d4a2785e6c9f58e68c0237c",
    "SensorGps": "83506ec89f3bbedbe9f39e46fdeee02f2691e7e6bfe0450409acfe6f846d9b2a",
    "EstimatorStatusFlags": "b48af525077636459d2cc9d5a9a249da1129f4e861c0206581d6df8545df075a",
    "FailsafeFlags": "7dc56dd2cf05e8cbbb9ea1f3f52d4fa40f919571352c7e279d4333fc3367bfb4",
    "SensorCombined": "ccac9a26fcf460228fe55459fe6710eb2e608665ff13141676805e98cbd5e462",
    "InputRc": "9cf91a3364d907d9ea65e6919712704398f5335a67852c7f1af443f9276322e1",
    "PregmeStatus": "7bcd5c62b25b3938e67f9e811fb7f080a2507e5974afdf9e8d372115ff16871b",
    "SafetyEvent": "e0d36d9c49c75ece8f7bf4742ed52e52e675984e134d8ed629dce5aeb6a2498b",
}
