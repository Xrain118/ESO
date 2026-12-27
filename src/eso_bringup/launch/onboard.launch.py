from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from hashlib import sha256
from pathlib import Path


def generate_launch_description():
    # Fail before starting the executable if the selected ROS overlay changed.
    inputs = Path(get_package_share_directory("pregme_control")) / "px4_inputs.sha256"
    schemas = Path(get_package_share_directory("px4_msgs")) / "msg"
    lines = inputs.read_text().splitlines()
    from px4_msgs.msg import VehicleStatus
    version = VehicleStatus.MESSAGE_VERSION
    expected = ["VehicleLocalPosition", "VehicleAttitude", "VehicleAngularVelocity",
                "VehicleStatus", "ControlAllocatorStatus", "VehicleLocalPositionSetpoint",
                "VehicleThrustSetpoint", "VehicleTorqueSetpoint"]
    if version == 4:
        expected.append("TimesyncStatus")
    if version not in (1, 4) or [line.split()[1:] for line in lines] != [
            [name + ".msg"] for name in expected]:
        raise RuntimeError("Incomplete or incompatible PX4 input manifest")
    for line in lines:
        digest, filename = line.split()
        if sha256((schemas / filename).read_bytes()).hexdigest() != digest:
            raise RuntimeError(f"px4_msgs overlay differs from the ESO build: {filename}")
    executable = (inputs.parent / "px4_target").read_text().strip()
    if executable == "pregme_hardware_shadow" and version == 4:
        profile = "px4_v118_shadow.yaml"
    elif executable == "pregme_control_node":
        profile = {1: "onboard_default.yaml", 4: "px4_v118_readonly.yaml"}[version]
    else:
        raise RuntimeError("Unsupported PX4 build target")
    default_config = str(
        Path(get_package_share_directory("eso_bringup"))
        / "config"
        / profile
    )
    config = LaunchConfiguration("config")
    return LaunchDescription(
        [
            DeclareLaunchArgument("config", default_value=default_config),
            Node(
                package="pregme_control",
                executable=executable,
                name="pregme_control",
                output="screen",
                parameters=[config],
            ),
        ]
    )
