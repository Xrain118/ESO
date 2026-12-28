#!/usr/bin/env python3
"""Verify live Mode 3 PregmeStatus ESO timestamps, profile SHA-256, and FullControlTraceV2 equation reconstruction."""

import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import rclpy
from eso_interfaces.msg import FullControlTrace, FullControlTraceV2, PregmeAllocation, PregmeStatus
from px4_msgs.msg import (
    ControlAllocatorStatus,
    OffboardControlMode,
    VehicleAngularVelocity,
    VehicleAttitude,
    VehicleControlMode,
    VehicleLandDetected,
    VehicleLocalPosition,
    VehicleStatus,
    VehicleThrustSetpoint,
    VehicleTorqueSetpoint,
)
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
import yaml


def main():
    exe = Path(sys.argv[1]).resolve()
    profile_path = Path(sys.argv[2]).resolve()
    repo_root = profile_path.parents[1]
    sys.path.insert(0, str(repo_root / "tools"))
    from analyze_full_trace import verify_full_trace_v2
    from profile_hash import compute_profile_hash

    raw_params = yaml.safe_load(profile_path.read_text(encoding="utf-8"))["pregme_control"]["ros__parameters"]
    expected_sha, expected_mark = compute_profile_hash(raw_params)
    cfg = raw_params["full_control"]

    env = os.environ.copy()
    env["ROS_DOMAIN_ID"] = "93"
    proc = subprocess.Popen(
        [str(exe), "--ros-args", "--params-file", str(profile_path)],
        env=env,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
    )
    os.environ["ROS_DOMAIN_ID"] = "93"
    rclpy.init()
    node = rclpy.create_node("mode3_diagnostics_harness")
    try:
        statuses = []
        traces_v1 = []
        traces_v2 = []
        thrusts = []
        torques = []
        heartbeats = []

        node.create_subscription(PregmeStatus, "/eso/pregme/status", statuses.append, 20)
        node.create_subscription(FullControlTrace, "/eso/pregme/full_trace", traces_v1.append, 50)
        node.create_subscription(FullControlTraceV2, "/eso/pregme/full_trace_v2", traces_v2.append, 50)
        node.create_subscription(OffboardControlMode, "/fmu/in/offboard_control_mode", heartbeats.append, 20)

        alloc_pub = node.create_publisher(PregmeAllocation, "/fmu/out/pregme_allocation", qos_profile_sensor_data)
        clock_pub = node.create_publisher(Clock, "/clock", 10)
        pos_pub = node.create_publisher(VehicleLocalPosition, "/fmu/out/vehicle_local_position", qos_profile_sensor_data)
        att_pub = node.create_publisher(VehicleAttitude, "/fmu/out/vehicle_attitude", qos_profile_sensor_data)
        gyro_pub = node.create_publisher(VehicleAngularVelocity, "/fmu/out/vehicle_angular_velocity", qos_profile_sensor_data)
        veh_pub = node.create_publisher(VehicleStatus, "/fmu/out/vehicle_status_v1", qos_profile_sensor_data)
        ca_pub = node.create_publisher(ControlAllocatorStatus, "/fmu/out/control_allocator_status", qos_profile_sensor_data)
        cm_pub = node.create_publisher(VehicleControlMode, "/fmu/out/vehicle_control_mode", qos_profile_sensor_data)
        land_pub = node.create_publisher(VehicleLandDetected, "/fmu/out/vehicle_land_detected", qos_profile_sensor_data)

        latest_thrust = {}

        def on_thrust(msg):
            thrusts.append(msg)
            latest_thrust[msg.timestamp_sample] = msg

        def on_torque(msg):
            torques.append(msg)
            t_msg = latest_thrust.get(msg.timestamp_sample)
            if t_msg is not None:
                ap = PregmeAllocation()
                ap.timestamp = int(msg.timestamp_sample)
                ap.timestamp_sample = int(msg.timestamp_sample)
                ap.eligible = False
                ap.accepting = False
                ap.blend = 0.0
                ap.native_thrust_z = float(t_msg.xyz[2])
                ap.native_torque = [float(x) for x in msg.xyz]
                ap.final_thrust_z = float(t_msg.xyz[2])
                ap.final_torque = [float(x) for x in msg.xyz]
                alloc_pub.publish(ap)

        node.create_subscription(VehicleThrustSetpoint, "/fmu/in/vehicle_thrust_setpoint", on_thrust, 50)
        node.create_subscription(VehicleTorqueSetpoint, "/fmu/in/vehicle_torque_setpoint", on_torque, 50)
        param_client = node.create_client(SetParameters, "/pregme_control/set_parameters")

        sim_us = 10_000_000

        def step_inputs(armed=False, offboard=False, landed=True):
            nonlocal sim_us
            sim_us += 10_000
            clk = Clock()
            clk.clock.sec = sim_us // 1_000_000
            clk.clock.nanosec = (sim_us % 1_000_000) * 1000
            # /clock and VehicleStatus travel through independent ROS callbacks.
            # Wait for the node's own ROS timestamp before sending this frame.
            deadline = time.monotonic() + 1.0
            while not statuses or statuses[-1].timestamp != sim_us:
                assert time.monotonic() < deadline, f"No clock echo for {sim_us}"
                clock_pub.publish(clk)
                until = time.monotonic() + 0.05
                while time.monotonic() < until and (not statuses or statuses[-1].timestamp != sim_us):
                    rclpy.spin_once(node, timeout_sec=0.002)

            land = VehicleLandDetected(timestamp=sim_us, landed=landed, freefall=False)
            land_pub.publish(land)

            cm = VehicleControlMode(
                timestamp=sim_us,
                flag_control_offboard_enabled=offboard,
                flag_control_allocation_enabled=True,
                flag_control_position_enabled=not offboard,
                flag_control_velocity_enabled=not offboard,
                flag_control_attitude_enabled=not offboard,
                flag_control_rates_enabled=not offboard,
            )
            cm_pub.publish(cm)

            vs = VehicleStatus(
                timestamp=sim_us,
                arming_state=VehicleStatus.ARMING_STATE_ARMED if armed else VehicleStatus.ARMING_STATE_DISARMED,
                nav_state=VehicleStatus.NAVIGATION_STATE_OFFBOARD if offboard else VehicleStatus.NAVIGATION_STATE_POSCTL,
                failsafe=False,
            )
            veh_pub.publish(vs)

            ca = ControlAllocatorStatus(
                timestamp=sim_us,
                torque_setpoint_achieved=True,
                thrust_setpoint_achieved=True,
                unallocated_torque=[0.0, 0.0, 0.0],
                unallocated_thrust=[0.0, 0.0, 0.0],
                handled_motor_failure_mask=0,
            )
            ca_pub.publish(ca)

            lp = VehicleLocalPosition(
                timestamp=sim_us,
                timestamp_sample=sim_us,
                xy_valid=True,
                z_valid=True,
                v_xy_valid=True,
                v_z_valid=True,
                x=0.0,
                y=0.0,
                z=0.0 if landed else -0.1,
                vx=0.0,
                vy=0.0,
                vz=0.0,
            )
            pos_pub.publish(lp)

            att = VehicleAttitude(timestamp=sim_us, timestamp_sample=sim_us, q=[1.0, 0.0, 0.0, 0.0])
            att_pub.publish(att)

            gyro = VehicleAngularVelocity(timestamp=sim_us, timestamp_sample=sim_us, xyz=[0.0, 0.0, 0.0])
            gyro_pub.publish(gyro)
            for _ in range(12):
                rclpy.spin_once(node, timeout_sec=0.002)

        assert param_client.wait_for_service(timeout_sec=5.0), "Parameter service unavailable"
        for _ in range(15):
            step_inputs(armed=False, offboard=False, landed=True)
            time.sleep(0.01)

        req = SetParameters.Request(
            parameters=[
                Parameter(name="mode", value=ParameterValue(type=ParameterType.PARAMETER_INTEGER, integer_value=3)),
                Parameter(name="enable_control_output", value=ParameterValue(type=ParameterType.PARAMETER_BOOL, bool_value=True)),
            ]
        )
        fut = param_client.call_async(req)
        while not fut.done():
            step_inputs(armed=False, offboard=False, landed=True)
            time.sleep(0.01)
        assert all(r.successful for r in fut.result().results)

        # Wait >= 1.15 s wall time for ground preparation window while feeding landed inputs, then arm + offboard + liftoff.
        prep_deadline = time.monotonic() + 1.25
        while time.monotonic() < prep_deadline:
            step_inputs(armed=False, offboard=False, landed=True)
            time.sleep(0.015)
        assert heartbeats, "Expected Offboard preparation heartbeats on ground"

        for i in range(25):
            step_inputs(armed=True, offboard=True, landed=(i < 2))
            time.sleep(0.015)

        active_statuses = [s for s in statuses if s.active_mode == 3 and s.output_enabled]
        assert len(active_statuses) >= 5, f"Expected active mode 3 statuses, got {len(active_statuses)}"
        assert all(
            s.parameter_set_sha256 == expected_sha and s.fixture_watermark == expected_mark and s.has_placeholder
            for s in statuses
        ), "Profile SHA-256 or watermark mismatch in PregmeStatus"
        assert all(
            s.position_eso_timestamp_sample > 0 and s.attitude_eso_timestamp_sample > 0
            for s in active_statuses
        ), "Active Mode 3 PregmeStatus must report non-zero ESO sample timestamps"
        assert len(traces_v1) >= 10 and len(traces_v2) == len(traces_v1)
        sent_keys = [m.timestamp_sample for m in torques]
        summary = verify_full_trace_v2(traces_v2, cfg, expected_mode=3, sent_keys=sent_keys)
        assert summary["valid_candidate_samples"] == len(sent_keys)
        assert active_statuses[-1].eso_update_count > 10
    finally:
        node.destroy_node()
        rclpy.shutdown()
        proc.send_signal(signal.SIGINT)
        proc.communicate(timeout=5)
    assert proc.returncode == 0


if __name__ == "__main__":
    main()
