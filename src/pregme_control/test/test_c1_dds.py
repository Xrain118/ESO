#!/usr/bin/env python3
"""本机合成 PX4 v1.18 八路 DDS 输入，验证 C1 只读节点。由 CTest 传入可执行文件。"""

import os
from pathlib import Path
import resource
import signal
import subprocess
import sys
import time

from eso_interfaces.msg import PregmeStatus
import px4_msgs.msg as px
from rcl_interfaces.srv import SetParametersAtomically
import rclpy
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data


CONFIG = Path(__file__).resolve().parents[3] / "config" / "px4_v118_readonly.yaml"
STATUS = "/eso/pregme/status"
REJECTED = (
    ("mode", 1), ("mode", 2), ("mode", 3),
    ("enable_control_output", True),
    ("allow_placeholder_in_sitl", True),
    ("use_sim_time", True),
    ("topics.vehicle_status", "/fmu/out/vehicle_status_v1"),
    ("topics.local_position", "/fmu/out/vehicle_local_position"),
    ("shadow.profile", "dragonfly_sitl_frd_v1"),
)


def check_startup(command):
    for key, value in REJECTED:
        override = f"{key}:={str(value).lower()}"
        result = subprocess.run(command + ["-p", override], capture_output=True, timeout=4)
        assert result.returncode != 0, override


def check_parameters(node):
    client = node.create_client(SetParametersAtomically, "/pregme_control/set_parameters_atomically")
    assert client.wait_for_service(timeout_sec=5), "只读节点的参数服务未就绪"
    for key, value in REJECTED:
        parameter = Parameter(key, value=value).to_parameter_msg()
        future = client.call_async(SetParametersAtomically.Request(parameters=[parameter]))
        rclpy.spin_until_future_complete(node, future, timeout_sec=2)
        assert future.done() and not future.result().result.successful, (key, value)


def check_graph(node, inputs):
    # 查询节点实际创建的端点。静默的控制发布器也不符合 C1。
    writers = dict(node.get_publisher_names_and_types_by_node("pregme_control", "/"))
    assert STATUS in writers and not any(t.startswith("/fmu/in/") for t in writers), writers
    readers = node.get_subscriber_names_and_types_by_node("pregme_control", "/")
    actual = {t for t, _ in readers if t.startswith("/fmu/out/")}
    assert actual == {"/fmu/out/" + name for name in inputs}, actual


def exercise(node):
    statuses = []
    node.create_subscription(PregmeStatus, STATUS, statuses.append, 10)
    # 以 10 ms 为基准拍，飞行状态每 50 拍发布一次，其余通道 50 或 100 Hz。
    position = px.VehicleLocalPosition(
        xy_valid=True, z_valid=True, v_xy_valid=True, v_z_valid=True,
        x=1.0, y=2.0, z=-3.0, vx=0.25,
    )
    allocator = px.ControlAllocatorStatus(thrust_setpoint_achieved=True, torque_setpoint_achieved=True)
    reference = px.VehicleLocalPositionSetpoint(x=2.5, yaw=0.5)
    gyro = px.VehicleAngularVelocity(xyz=[0.5, 0.0, -0.5])
    inputs = {
        "vehicle_local_position_v1": (position, 2),
        "vehicle_attitude": (px.VehicleAttitude(q=[1.0, 0.0, 0.0, 0.0]), 2),
        "vehicle_angular_velocity": (gyro, 1),
        "vehicle_status_v4": (px.VehicleStatus(arming_state=px.VehicleStatus.ARMING_STATE_DISARMED), 50),
        "control_allocator_status": (allocator, 2),
        "vehicle_local_position_setpoint": (reference, 2),
        "vehicle_thrust_setpoint": (px.VehicleThrustSetpoint(xyz=[0.25, -0.125, -0.5]), 1),
        "vehicle_torque_setpoint": (px.VehicleTorqueSetpoint(xyz=[0.125, -0.125, 0.0]), 1),
    }
    pubs = {
        key: node.create_publisher(type(message), "/fmu/out/" + key, qos_profile_sensor_data)
        for key, (message, _) in inputs.items()
    }
    tick = 0

    def pump(seconds, omit=None):
        nonlocal tick
        start = len(statuses)
        due = time.monotonic()
        end = due + seconds
        while time.monotonic() < end:
            if time.monotonic() >= due:
                for key, (msg, divisor) in inputs.items():
                    if key == omit or tick % divisor:
                        continue
                    msg.timestamp = 1_000_000 + tick * 10_000
                    if hasattr(msg, "timestamp_sample"):
                        msg.timestamp_sample = msg.timestamp - 500
                    pubs[key].publish(msg)
                tick += 1
                due += 0.01
            rclpy.spin_once(node, timeout_sec=max(0.0, due - time.monotonic()))
        assert len(statuses) > start, "没有新的状态回显"
        return statuses[-1]

    check_parameters(node)
    pump(1.1)
    check_graph(node, inputs)
    start = len(statuses)
    healthy = pump(1.2)
    window = statuses[start:]
    assert len({m.vehicle_status_timestamp for m in window}) >= 2
    assert all(m.input_valid and not m.fault_flags and m.validity_flags == 255 for m in window)
    assert list(healthy.position_ned) == [1.0, 2.0, -3.0] and healthy.velocity_ned[0] == 0.25
    assert list(healthy.attitude_wxyz) == [1.0, 0.0, 0.0, 0.0]
    assert list(healthy.angular_velocity_frd) == list(gyro.xyz)
    assert healthy.reference_position_ned[0] == reference.x and healthy.reference_yaw_ned == reference.yaw
    assert list(healthy.native_thrust_setpoint_frd) == [0.25, -0.125, -0.5]
    assert list(healthy.native_torque_setpoint_frd) == [0.125, -0.125, 0.0]

    # 2 Hz 的状态通道有独立的 750 ms 窗口。角速度仍须遵守 200 ms 超时。
    stale = pump(0.4, "vehicle_angular_velocity")
    assert not stale.input_valid and stale.fault_flags & PregmeStatus.FAULT_ANGULAR_VELOCITY
    stale = pump(0.9, "vehicle_status_v4")
    assert not stale.input_valid and stale.fault_flags & PregmeStatus.FAULT_VEHICLE_STATUS
    assert pump(0.65).input_valid

    for key, value in (
        ("handled_motor_failure_mask", 1),
        ("motor_stop_mask", 1),
        ("actuator_group_preflight_check_active", True),
    ):
        setattr(allocator, key, value)
        rejected = pump(0.15)
        assert rejected.fault_flags & PregmeStatus.FAULT_ALLOCATOR_STATUS, key
        assert not rejected.validity_flags & PregmeStatus.VALID_ALLOCATOR_STATUS, key
        setattr(allocator, key, type(value)())
        assert pump(0.15).input_valid, key

    reference.yaw = float("nan")
    assert not pump(0.15).validity_flags & PregmeStatus.VALID_REFERENCE
    reference.yaw = 0.5
    gyro.timestamp_sample -= 20_000
    pubs["vehicle_angular_velocity"].publish(gyro)
    assert pump(0.10, "vehicle_angular_velocity").fault_flags & PregmeStatus.FAULT_TIMESTAMP
    assert pump(0.15).input_valid
    # 与机载分支状态布局一致。7 对应 EsoStatus::NeedsReset。
    assert all(not (m.active_mode or m.requested_mode or m.output_enabled or m.has_placeholder
                    or m.eso_update_count or m.position_eso_timestamp_sample
                    or m.attitude_eso_timestamp_sample) and
               m.position_eso_status == m.attitude_eso_status == 7 for m in statuses)
    check_graph(node, inputs)


def main(executable):
    if not __debug__:
        raise RuntimeError("此测试需要启用 Python 断言")
    os.environ.update(ROS_LOCALHOST_ONLY="1", ROS_DOMAIN_ID="149")
    resource.setrlimit(resource.RLIMIT_CORE, (0, 0))
    assert (px.VehicleLocalPosition.MESSAGE_VERSION, px.VehicleStatus.MESSAGE_VERSION) == (1, 4)
    command = [executable, "--ros-args", "--params-file", str(CONFIG)]
    check_startup(command)
    rclpy.init(args=[])
    node = rclpy.create_node("dragonfly_c1_synthetic_inputs")
    process = subprocess.Popen(command)
    try:
        exercise(node)
        assert process.poll() is None
    finally:
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()
            raise
        finally:
            node.destroy_node()
            rclpy.shutdown()
    assert process.returncode == 0, process.returncode


if __name__ == "__main__":
    main(sys.argv[1])
