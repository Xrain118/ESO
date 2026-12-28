#!/usr/bin/env python3
"""仅在空的本机 ROS 域注入未解锁合成八路。不得与飞控或桥接进程共用。"""

import argparse
import csv
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time

import px4_msgs.msg as px
import rclpy
from eso_interfaces.msg import PregmeStatus as Status, SafetyEvent, TriInput
from rcl_interfaces.srv import SetParametersAtomically as Set
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.serialization import serialize_message
from rosgraph_msgs.msg import Clock


CONFIG = Path(__file__).resolve().parents[1] / "config/shadow_tri_vector.yaml"
OUT = "/fmu/out/"
ESO = "/eso/pregme/"
STATUS = ESO + "status"
TOPICS = {STATUS: Status, ESO + "tri_input": TriInput, ESO + "safety_event": SafetyEvent}
MONITORS = dict(offboard_control_mode=px.OffboardControlMode, vehicle_command=px.VehicleCommand,
                vehicle_thrust_setpoint=px.VehicleThrustSetpoint, vehicle_torque_setpoint=px.VehicleTorqueSetpoint,
                actuator_motors=px.ActuatorMotors, actuator_servos=px.ActuatorServos)


def spin(node, seconds):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=max(0., end - time.monotonic()))


def transaction(node, client, expected, **fields):
    request = Set.Request(parameters=[Parameter(k, value=v).to_parameter_msg() for k, v in fields.items()])
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=2)
    result = future.result().result
    print("参数", fields, result, flush=True)
    assert result.successful == expected


def cpu(pid):
    fields = Path(f"/proc/{pid}/stat").read_text().split()
    return sum(map(int, fields[13:15])) / os.sysconf("SC_CLK_TCK")


def graph(node, stamp, log):
    writers = [t for t, _ in node.get_topic_names_and_types()
               if t.startswith("/fmu/in/") and node.count_publishers(t)]
    names = dict(node.get_publisher_names_and_types_by_node("pregme_control", "/"))
    print(json.dumps([stamp, writers, names]), file=log, flush=True)
    assert not writers and TOPICS.keys() <= names.keys(), (writers, names)


def run(node, exe, dest):
    assert {n for n, _ in node.get_node_names_and_namespaces()} == {node.get_name()}
    assert not any(t.startswith(("/fmu/", "/eso/", "/clock")) for t, _ in node.get_topic_names_and_types())
    pos = px.VehicleLocalPosition(xy_valid=True, z_valid=True, v_xy_valid=True, v_z_valid=True, z=-1.)
    ref = px.VehicleLocalPositionSetpoint(z=-1.)
    alloc = px.ControlAllocatorStatus(thrust_setpoint_achieved=True, torque_setpoint_achieved=True)
    vehicle = px.VehicleStatus(nav_state=px.VehicleStatus.NAVIGATION_STATE_POSCTL,
                               arming_state=px.VehicleStatus.ARMING_STATE_DISARMED)
    thrust, torque = px.VehicleThrustSetpoint(), px.VehicleTorqueSetpoint()
    inputs = dict(vehicle_status_v1=vehicle, vehicle_attitude=px.VehicleAttitude(q=[1., 0., 0., 0.]),
                  vehicle_angular_velocity=px.VehicleAngularVelocity(), control_allocator_status=alloc,
                  vehicle_local_position_setpoint=ref, vehicle_thrust_setpoint=thrust,
                  vehicle_torque_setpoint=torque, vehicle_local_position=pos)
    pubs = {name: node.create_publisher(type(m), OUT + name, qos_profile_sensor_data)
            for name, m in inputs.items()}
    clock = node.create_publisher(Clock, "/clock", 10)
    statuses, events, forbidden = [], [], []
    node.create_subscription(Status, STATUS, statuses.append, 100)
    node.create_subscription(SafetyEvent, ESO + "safety_event", events.append, 100)
    for name, cls in MONITORS.items():
        node.create_subscription(cls, "/fmu/in/" + name, forbidden.append, qos_profile_sensor_data)
    topics = [*TOPICS, "/clock", *[OUT + k for k in inputs]]
    client = node.create_client(Set, "/pregme_control/set_parameters_atomically")
    # 独立保存探针实际收到的事件，包括录包器尚未订阅时的启动故障。
    process = subprocess.Popen([exe, "--ros-args", "--params-file", str(CONFIG), "-p", "mode:=0"])
    recorder = None
    try:
        assert client.wait_for_service(timeout_sec=5)
        recorder = subprocess.Popen(["ros2", "bag", "record", "-o", str(dest / "bag"), *topics],
                                    stdin=subprocess.DEVNULL)
        spin(node, 2.)
        for topic in topics:
            assert any("rosbag2" in e.node_name for e in node.get_subscriptions_info_by_topic(topic)), topic
        assert statuses and not statuses[-1].requested_mode
        n = 0
        checks = {}
        traces = (dest / "graph.jsonl").open("x")
        raw = (dest / "phases.csv").open("x")
        phases = csv.writer(raw)
        phases.writerow(["phase", "first_s", "last_s", "start_ns", "end_ns", "cpu_start", "cpu_end",
                         "statuses", "valid", "last_flags", "messages"])

        def phase(label, count, fault=0):
            nonlocal n
            first, tick = len(statuses), n
            start_cpu, start = cpu(process.pid), time.monotonic_ns()
            for i in range(count):
                s = 1000000 + n * 10000
                if label != "no_clock":
                    c = Clock()
                    c.clock.sec, c.clock.nanosec = s // 1000000, (s % 1000000) * 1000
                    clock.publish(c)
                # 10 秒周期，两个模式逐拍使用相同的归一化输入。T 和指令戳错开半拍。
                angle = math.tau * (i % 1000) / 1000
                thrust.xyz = [0.004 * math.sin(angle), -0.003 * math.cos(angle), -0.4]
                torque.xyz = [0.01 * math.cos(angle), 0.015 * math.sin(angle), -0.02 * math.cos(2*angle)]
                pos.vx = 0.01 * math.sin(angle)
                for key, msg in inputs.items():
                    if msg is vehicle and n % 50:
                        continue
                    stamp = s + (5000 if msg is ref or msg is thrust or msg is torque else 0)
                    msg.timestamp = stamp
                    if hasattr(msg, "timestamp_sample"):
                        msg.timestamp_sample = stamp
                    if label == "regress" and msg is torque:
                        msg.timestamp_sample -= 900000
                    if label == "duplicate" and msg is pos:
                        msg.timestamp_sample = 1000000 + (tick - 1) * 10000
                    pubs[key].publish(msg)
                if i % 100 == 0:
                    graph(node, s, traces)
                    print(label, i, time.monotonic_ns(), cpu(process.pid), flush=True)
                n += 1
                spin(node, (start + (i+1)*10000000 - time.monotonic_ns()) * 1e-9)
            end, end_cpu = time.monotonic_ns(), cpu(process.pid)
            rows = statuses[first:]
            flags = rows[-1].fault_flags
            row = [label, 1000000+tick*10000, s, start, end, start_cpu, end_cpu, len(rows),
                   sum(m.input_valid for m in rows), flags, len(forbidden)]
            phases.writerow(row)
            raw.flush()
            print(row, rows[-1].reason, flush=True)
            assert not forbidden and process.poll() is None and recorder.poll() is None
            if fault:
                checks[label] = bool(flags & fault and not rows[-1].input_valid
                                     and not rows[-1].position_eso_timestamp_sample)
            else:
                checks[label] = rows[-1].input_valid and not flags
            return rows

        phase("warm", 100)
        native = phase("native", 1000)
        transaction(node, client, True, mode=1)
        phase("init", 100)
        shadow = phase("shadow", 6000)
        transaction(node, client, False, mode=0, state_timeout_ms=201)
        phase("atomic", 40)
        assert statuses[-1].requested_mode == 1
        ref.x = ref.y = math.nan
        phase("unset", 40, Status.FAULT_REFERENCE)
        ref.y = 0.
        phase("single_nan", 40, Status.FAULT_NON_FINITE)
        ref.x = 0.
        phase("relock", 40)
        pos.x = 3.
        phase("boundary", 40, Status.FAULT_POSITION_ENVELOPE)
        pos.x = 0.
        phase("recover", 40)
        alloc.thrust_setpoint_achieved = False
        phase("allocator", 40, Status.FAULT_ALLOCATOR_STATUS)
        alloc.thrust_setpoint_achieved = True
        phase("resume", 40)
        pos.xy_reset_counter = 1
        phase("ekf_reset", 40)
        phase("regress", 40, Status.FAULT_TIMESTAMP)
        phase("fresh", 40)
        phase("duplicate", 40, Status.FAULT_LOCAL_POSITION)
        phase("restore", 40)
        phase("no_clock", 40, Status.FAULT_SIMULATION_CONTEXT)
        phase("restart", 40)
        transaction(node, client, True, mode=0)
        phase("exit", 50)
        graph(node, n, traces)
        print("检查", checks, "事件", len(events), "飞控消息", len(forbidden), flush=True)
        assert all(checks.values()) and not forbidden
        assert all(m.active_mode == 0 and not m.position_eso_timestamp_sample for m in native)
        assert all(m.active_mode == 1 for m in shadow)
        assert all(m.active_mode < 2 and not (m.algorithm_ready or m.output_enabled or
                   m.attitude_eso_timestamp_sample or any(m.thrust_setpoint_frd) or
                   any(m.torque_setpoint_frd)) for m in statuses)
        assert any(e.fault_flags & Status.FAULT_ESTIMATOR_RESET for e in events)
        assert any(e.source == SafetyEvent.SOURCE_PARAMETERS for e in events)
    finally:
        for p in (recorder, process):
            if p and p.poll() is None:
                p.send_signal(signal.SIGINT)
                print("进程退出", p.pid, p.wait(timeout=15))
        with (dest / "events.cdr.jsonl").open("x") as log:
            for e in events:
                print(json.dumps([e.event_sequence, serialize_message(e).hex()]), file=log)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("executable", type=Path)
    parser.add_argument("destination", type=Path)
    args = parser.parse_args()
    if not __debug__ or os.getenv("ROS_LOCALHOST_ONLY") != "1" or os.getenv("ROS_DOMAIN_ID") != "168":
        raise SystemExit("需要断言与独立回环域 168")
    if subprocess.run(["pgrep", "-x", "px4|MicroXRCEAgent|uxrce_dds_client"]).returncode != 1:
        raise SystemExit("需要隔离环境")
    args.destination.mkdir()
    rclpy.init(args=[])
    probe = rclpy.create_node("tri_m4_synthetic_probe")
    try:
        spin(probe, 1.)
        run(probe, args.executable, args.destination)
    finally:
        probe.destroy_node()
        rclpy.shutdown()
