#!/usr/bin/env python3
"""离线回放 Dragonfly 原生 SITL ULog 的八路 PX4 输入，检查模式 1 影子观测。

先加载 ROS 2 Humble、v1.16.2 px4_msgs 和本仓库 install/local_setup.bash。
使用 PYTHONNOUSERSITE=1 python3 tools/replay_dragonfly_ulog.py <日志.ulg>。
起点相对 ULog 开始时刻，默认取日志中间 8 秒。输出 JSON 仅描述本机回放。
"""

import argparse
from collections import Counter, defaultdict
import hashlib
import json
import math
import os
from pathlib import Path
import signal
import site
import subprocess
import sys
import time

import numpy as np
import yaml

from eso_interfaces.msg import PregmeStatus
import px4_msgs.msg as px
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock

try:
    from pyulog import ULog
except ModuleNotFoundError:
    # ROS Humble 保持系统 NumPy。仅在导入 pyulog 时查找用户安装的包。
    sys.path.append(site.getusersitepackages())
    try:
        from pyulog import ULog
    finally:
        sys.path.pop()


ROOT = Path(__file__).resolve().parents[1]
EXE = ROOT / "install/pregme_control/lib/pregme_control/pregme_control_node"
CONFIG = ROOT / "config/shadow_dragonfly_sitl.yaml"
PROFILE = "dragonfly_sitl_frd_v1"
NAME = "dragonfly_shadow_replay"
# 同一发布时间先发送指令与姿态，再发送速度测量，跨主题不假设 DDS 严格有序。
INPUTS = {
    "vehicle_status": px.VehicleStatus,
    "control_allocator_status": px.ControlAllocatorStatus,
    "vehicle_local_position_setpoint": px.VehicleLocalPositionSetpoint,
    "vehicle_thrust_setpoint": px.VehicleThrustSetpoint,
    "vehicle_torque_setpoint": px.VehicleTorqueSetpoint,
    "vehicle_attitude": px.VehicleAttitude,
    "vehicle_local_position": px.VehicleLocalPosition,
    "vehicle_angular_velocity": px.VehicleAngularVelocity,
}
OUTPUTS = {
    "offboard_control_mode": px.OffboardControlMode,
    "vehicle_thrust_setpoint": px.VehicleThrustSetpoint,
    "vehicle_torque_setpoint": px.VehicleTorqueSetpoint,
    "vehicle_command": px.VehicleCommand,
}


def check_version(log):
    cfg = yaml.safe_load(CONFIG.read_bytes())["pregme_control"]["ros__parameters"]
    if (cfg["mode"] != 1 or cfg["enable_control_output"] or not cfg["use_sim_time"]
            or cfg["allow_placeholder_in_sitl"] or cfg["shadow"]["profile"] != PROFILE):
        raise ValueError("只允许原始的 Dragonfly 仿真只读影子配置")
    version = log.get_version_info_str()
    if (version != "v1.16.2" or log.msg_info_dict["ver_hw"] != "PX4_SITL"
            or log.msg_info_dict["ver_sw"] != "54f0455ffcd755534539a7cf33a09a20bf71d29d"
            or (px.VehicleLocalPosition.MESSAGE_VERSION, px.VehicleStatus.MESSAGE_VERSION) != (0, 1)):
        raise ValueError("需要 PX4 v1.16.2 SITL 日志及对应 px4_msgs")
    model = yaml.safe_load((ROOT / "config" / (PROFILE + ".yaml")).read_bytes())
    expected = {"CA_METHOD": 3, "CA_ROTOR_COUNT": 6, "DF_EN": 1}
    expected.update({k: float(np.float32(v)) for k, v in model.items() if k.startswith("DF_")})
    for key, value in expected.items():
        if log.initial_parameters.get(key) != value:
            raise ValueError(f"日志与模型不一致，{key} 应为 {value}")
    if any(k.startswith("DF_") or k in expected for _, k, _ in log.changed_parameters):
        raise ValueError("日志中途改动过分配参数")
    return {
        "px4_version": version, "px4_commit": log.msg_info_dict["ver_sw"],
        "checked_parameters": expected,
        "profile_sha256": cfg["shadow"]["parameter_set_sha256"],
        "node_sha256": hashlib.sha256(EXE.read_bytes()).hexdigest(),
    }


def build_frames(log, start, end):
    # 按原始 timestamp 回放。timestamp_sample 和全部载荷字段保留 ULog 原值。
    frames = defaultdict(list)
    counts = {}
    for key, cls in INPUTS.items():
        data = log.get_dataset(key, multi_instance=0).data
        stamps = data["timestamp"]
        rows = np.flatnonzero((stamps >= start) & (stamps < end))
        if not len(rows) or np.any(stamps[rows][1:] < stamps[rows][:-1]):
            raise ValueError(f"{key} 无样本或发布时间倒退")
        columns = {}
        for field, kind in cls.get_fields_and_field_types().items():
            if "[" in kind:
                size = int(kind.split("[")[1][:-1])
                columns[field] = np.column_stack(
                    [data[f"{field}[{i}]"][rows] for i in range(size)]
                ).tolist()
            else:
                values = data[field][rows]
                columns[field] = (values.astype(bool) if kind == "boolean" else values).tolist()
        counts[key] = len(rows)
        for i, stamp in enumerate(columns["timestamp"]):
            frames[stamp].append((key, cls(**{k: v[i] for k, v in columns.items()})))
    return sorted(frames.items()), counts


def check_domain(node, started):
    allowed = [(NAME, "/")]
    if started:
        allowed.append(("pregme_control", "/"))
    unexpected = Counter(node.get_node_names_and_namespaces()) - Counter(allowed)
    if unexpected:
        raise RuntimeError(f"测试域发现其他节点，停止回放 {unexpected}")


def replay(node, frames, start, end, metadata):
    statuses = []
    outputs = dict.fromkeys(OUTPUTS, 0)
    pubs = {
        key: node.create_publisher(
            cls, "/fmu/out/" + key + ("_v1" if key == "vehicle_status" else ""),
            qos_profile_sensor_data,
        )
        for key, cls in INPUTS.items()
    }
    clock = node.create_publisher(Clock, "/clock", 10)

    def on_status(msg):
        if (msg.requested_mode != 1 or msg.active_mode != 1 or msg.output_enabled
                or msg.fixture_id != PROFILE or msg.parameter_set_sha256 != metadata["profile_sha256"]):
            raise RuntimeError("影子模式、输出门控或配置身份异常")
        statuses.append(msg)

    def on_command(key, _msg):
        outputs[key] += 1
        raise RuntimeError(f"影子回放检测到控制发布 {outputs}")

    node.create_subscription(PregmeStatus, "/eso/pregme/status", on_status, 50)
    command = [str(EXE), "--ros-args", "--params-file", str(CONFIG)]
    # 所有控制端点都重映射至本地计数主题，额外检查实际 ROS 图。
    for key, cls in OUTPUTS.items():
        sink = "/eso_replay/blocked/" + key
        command.extend(["-r", f"/fmu/in/{key}:={sink}"])
        node.create_subscription(
            cls, sink, lambda msg, k=key: on_command(k, msg), qos_profile_sensor_data
        )

    deadline = time.monotonic() + 1.0
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
        check_domain(node, False)

    process = subprocess.Popen(command, stdout=sys.stderr)
    try:
        deadline = time.monotonic() + 5.0
        while not (statuses and clock.get_subscription_count()
                   and all(p.get_subscription_count() for p in pubs.values())):
            if process.poll() is not None or time.monotonic() >= deadline:
                raise RuntimeError("本仓影子节点启动失败或八路输入未完成发现")
            rclpy.spin_once(node, timeout_sec=0.05)
            check_domain(node, True)
        writers = node.get_publisher_names_and_types_by_node("pregme_control", "/")
        if any(t.startswith(("/fmu/in/", "/eso_replay/blocked/")) for t, _ in writers):
            raise RuntimeError("影子配置创建了飞控发布者")
        statuses.clear()
        epoch = time.monotonic()
        worst_lag = 0.0
        for stamp, events in frames:
            due = epoch + (stamp - start) * 1e-6
            while time.monotonic() < due:
                rclpy.spin_once(node, timeout_sec=max(0.0, due - time.monotonic()))
            check_domain(node, True)
            if process.poll() is not None:
                raise RuntimeError("影子节点提前退出")
            clk = Clock()
            clk.clock.sec, us = divmod(stamp, 1_000_000)
            clk.clock.nanosec = us * 1000
            clock.publish(clk)
            for key, message in events:
                pubs[key].publish(message)
            worst_lag = max(worst_lag, time.monotonic() - due)
        # 只统计播放窗内的状态，末尾再短暂接收排队的计数消息。
        while time.monotonic() < epoch + (end - start) * 1e-6:
            rclpy.spin_once(node, timeout_sec=0.001)
        window = [m for m in statuses if start <= m.timestamp < end]
        until = time.monotonic() + 0.05
        while time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=0.005)
        check_domain(node, True)
    finally:
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()
            raise
    if process.returncode or not window:
        raise RuntimeError(f"退出码 {process.returncode}，状态帧数 {len(window)}")
    return window, outputs, round(worst_lag * 1000, 3)


def summarize(statuses, start):
    faults = Counter()
    runs = []
    previous_ok = False
    warming_up = 0
    updates = {"position": set(), "attitude": set()}
    for m in statuses:
        if m.fault_flags:
            faults.update(m.reason.split(","))
        for channel, stamp, code in (
            ("position", m.position_eso_timestamp_sample, m.position_eso_status),
            ("attitude", m.attitude_eso_timestamp_sample, m.attitude_eso_status),
        ):
            if stamp and code == 1:
                updates[channel].add(stamp)
        valid = (m.input_valid and not m.fault_flags and m.validity_flags == 255
                 and m.position_eso_timestamp_sample and m.attitude_eso_timestamp_sample
                 and m.position_eso_status <= 1 and m.attitude_eso_status <= 1)
        if not valid and not runs:
            warming_up += 1
        if valid:
            t = (m.timestamp - start) / 1e6
            if not previous_ok:
                runs.append([t, t, 0])
            runs[-1][1] = t
            runs[-1][2] += 1
        previous_ok = valid
    valid_count = sum(r[2] for r in runs)
    return {
        "status_count": len(statuses), "valid_count": valid_count,
        "before_first_valid": warming_up,
        "invalid_after_first_valid": len(statuses) - warming_up - valid_count,
        "max_status_gap_ms": max(
            (b.timestamp - a.timestamp for a, b in zip(statuses, statuses[1:])), default=0
        ) / 1000,
        "valid_intervals_s": [{"first": a, "last": b, "samples": n} for a, b, n in runs],
        "longest_valid_s": round(max((b - a for a, b, _ in runs), default=0.0), 6),
        "fault_status_counts": faults,
        "eso_updates_total": statuses[-1].eso_update_count,
        "eso_faults_total": statuses[-1].eso_fault_count,
        # 状态发布频率低于观测器，逐通道仅能统计状态中实际可见的不重复积分拍数。
        "observed_integrations": {key: len(stamps) for key, stamps in updates.items()},
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("ulog", type=Path)
    parser.add_argument("--start-s", type=float, help="相对 ULog 起始的秒数")
    parser.add_argument("--duration-s", type=float, default=8.0, help="回放时长，秒")
    args = parser.parse_args()
    if args.start_s is not None and (not math.isfinite(args.start_s) or args.start_s < 0):
        parser.error("起始秒数必须为非负有限数")
    if not math.isfinite(args.duration_s) or args.duration_s <= 0:
        parser.error("时长必须为正有限数")
    log = ULog(str(args.ulog), message_name_filter_list=list(INPUTS))
    metadata = check_version(log)
    duration = round(args.duration_s * 1e6)
    offset = ((log.last_timestamp - log.start_timestamp - duration) // 2
              if args.start_s is None else round(args.start_s * 1e6))
    start = log.start_timestamp + offset
    end = start + duration
    if offset < 0 or end > log.last_timestamp:
        parser.error("回放窗口超出日志范围")
    frames, counts = build_frames(log, start, end)
    os.environ.update(ROS_LOCALHOST_ONLY="1", ROS_DOMAIN_ID="151")
    rclpy.init(args=[])
    node = rclpy.create_node(NAME)
    try:
        statuses, outputs, lag = replay(node, frames, start, end, metadata)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    report = dict(metadata, start_s=offset / 1e6, duration_s=duration / 1e6,
                  ulog_sha256=hashlib.sha256(args.ulog.read_bytes()).hexdigest(),
                  inputs=counts, outputs=outputs, worst_publish_lag_ms=lag,
                  **summarize(statuses, start))
    print(json.dumps(report, indent=2, allow_nan=False))
    return 0 if report["valid_count"] and all(report["observed_integrations"].values()) else 1


if __name__ == "__main__":
    raise SystemExit(main())
