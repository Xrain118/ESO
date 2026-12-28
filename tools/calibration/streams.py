"""Read files only. PX4 / ROS arrays use the actual local field names."""

import csv
import re

import numpy as np

from .common import D0, HOME, check

TYPES = dict(
    vehicle_local_position="VehicleLocalPosition",
    vehicle_attitude="VehicleAttitude",
    vehicle_angular_velocity="VehicleAngularVelocity",
    vehicle_thrust_setpoint="VehicleThrustSetpoint",
    vehicle_torque_setpoint="VehicleTorqueSetpoint",
    control_allocator_status="ControlAllocatorStatus",
    battery_status="BatteryStatus",
    actuator_motors="ActuatorMotors",
    timesync_status="TimesyncStatus",
    status="PregmeStatus",
)
V, Q, W, F, T, A, B, M, S, H = TYPES
PRIMARY = (Q, F, T, V, W)
FIELDS = {
    V: "x y z xy_valid z_valid xy_reset_counter z_reset_counter vx vy vz v_xy_valid v_z_valid vxy_reset_counter vz_reset_counter",
    Q: "q quat_reset_counter",
    W: "xyz",
    F: "xyz",
    T: "xyz",
    A: "unallocated_torque unallocated_thrust actuator_saturation",
    B: "voltage_v current_a",
    M: "control",
    S: "remote_timestamp source_protocol observed_offset estimated_offset round_trip_time",
    H: "active_mode fault_flags input_valid fixture_watermark position_eso_status attitude_eso_status position_eso_dt_s attitude_eso_dt_s "
    "position_eso_timestamp_sample attitude_eso_timestamp_sample position_eso_thrust_timestamp_sample "
    "position_eso_attitude_timestamp_sample attitude_eso_torque_timestamp_sample "
    "position_eso_disturbance_hat_ned_m_s2 attitude_eso_disturbance_hat_frd_rad_s2",
}


def bag(path, x500, d0=D0, *, with_record_ns=False):
    from rosbags.rosbag2 import Reader
    from rosbags.typesys import Stores, get_types_from_msg, get_typestore

    lib = get_typestore(Stores.EMPTY)
    px = HOME / ("px4_ros2_ws" if x500 else "px4_ros2_ws_v118") / "src/px4_msgs/msg"
    with Reader(path) as reader:
        streams = {}
        for c in reader.connections:
            topic = re.sub(r"_v\d+$", "", c.topic.removeprefix("/fmu/out/"))
            if c.topic == "/eso/pregme/status":
                topic = H
            if topic not in TYPES:
                continue
            folder = d0 / "src/eso_interfaces/msg" if topic == H else px
            type_name = ("eso_interfaces" if topic == H else "px4_msgs") + "/msg/" + TYPES[topic]
            check(c.msgtype == type_name, "消息类型不符 " + c.topic)
            lib.register(get_types_from_msg((folder / (TYPES[topic] + ".msg")).read_text(), type_name))
            streams[c.id] = topic
        if streams:
            for c, ts, raw in reader.messages(
                connections=[c for c in reader.connections if c.id in streams]
            ):
                m = lib.deserialize_cdr(raw, c.msgtype)
                topic = streams[c.id]
                record = {k: getattr(m, k) for k in FIELDS[topic].split() if hasattr(m, k)}
                event = (
                    topic,
                    int(getattr(m, "timestamp_sample", m.timestamp)),
                    int(m.timestamp),
                    int(m.timestamp if x500 else ts // 1000),
                    record,
                )
                yield (ts, event) if with_record_ns else event


def from_flat(topic, row):
    data = {}
    for name in FIELDS[topic].split():
        if name in row:
            data[name] = row[name]
        else:
            indices = sorted(
                int(k[len(name) + 1 : -1]) for k in row if k.startswith(name + "[") and k.endswith("]")
            )
            if indices:
                check(
                    indices == list(range(len(indices))) and len(indices) <= 16,
                    "数组索引缺项或越界 " + name,
                )
                data[name] = np.array([row[f"{name}[{i}]"] for i in indices])
    pub = int(row["timestamp"])
    return (
        topic,
        int(row.get("timestamp_sample", 0 if topic in PRIMARY else pub)),
        pub,
        int(row.get("receipt_us", pub)),
        data,
    )


def ulog(path):
    from pyulog import ULog

    data = ULog(str(path), message_name_filter_list=list(TYPES))
    events = []
    for stream in data.data_list:
        if stream.multi_id != 0 or stream.name not in TYPES:
            continue
        for i in range(len(stream.data["timestamp"])):
            events.append(from_flat(stream.name, {k: v[i] for k, v in stream.data.items()}))
    return sorted(events, key=lambda e: (e[2], e[0] in (V, W)))


def csv_events(path):
    with path.open(encoding="utf-8-sig") as f:
        reader = csv.DictReader(f)
        header = reader.fieldnames or []
        check(
            {"topic", "timestamp"} <= set(header) and len(header) == len(set(header)),
            "事件 CSV 缺字段或重复列",
        )
        for row in reader:
            check(
                None not in row and row.get("timestamp"),
                f"事件 CSV 行 {reader.line_num} 缺时间或列数错误",
            )
            topic = row["topic"]
            check(topic in TYPES, "未知 CSV 话题")
            data = {}
            for k, v in row.items():
                if k == "topic" or not v:
                    continue
                if k == "fixture_watermark":
                    data[k] = v
                elif "timestamp" in k or k in (
                    "receipt_us",
                    "observed_offset",
                    "estimated_offset",
                    "round_trip_time",
                ):
                    check(re.fullmatch(r"-?[0-9]+", v), f"事件 CSV 行 {reader.line_num} 时间须为整数")
                    data[k] = int(v)
                else:
                    data[k] = float(v)
                    check(np.isfinite(data[k]), f"事件 CSV 行 {reader.line_num} 非有限数值")

            yield from_flat(topic, data)


def stream(path, x500=False, d0=D0):
    if path.is_dir() or path.suffix in (".db3", ".mcap"):
        return bag(path, x500, d0)
    if path.suffix == ".ulg":
        return ulog(path)
    check(path.suffix == ".csv", "不支持的日志格式")
    return csv_events(path)
