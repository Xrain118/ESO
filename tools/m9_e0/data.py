"""Read immutable copies in recorded order, including nonfinite sensor values."""

import csv
import hashlib
import json
import re
import sqlite3
from collections import defaultdict
from contextlib import closing, ExitStack
from pathlib import Path

import numpy as np
import yaml

from tools.calibration.common import check
from tools.calibration.streams import V, Q, W, F, T, A, B, M, S, H, PRIMARY
from tools.flight_recorder import topics

U = "vehicle_status"
L = "vehicle_land_detected"
R = "manual_control_setpoint"
I = "sensor_combined"
E = "safety_event"
FIELDS = {
    V: "x y z vx vy vz xy_valid z_valid v_xy_valid v_z_valid xy_reset_counter z_reset_counter vxy_reset_counter vz_reset_counter",
    Q: "q quat_reset_counter",
    W: "xyz",
    F: "xyz",
    T: "xyz",
    A: "thrust_setpoint_achieved torque_setpoint_achieved actuator_saturation unallocated_thrust unallocated_torque handled_motor_failure_mask motor_stop_mask",
    B: "voltage_v current_a remaining connected",
    S: "remote_timestamp observed_offset estimated_offset round_trip_time source_protocol",
    H: "requested_mode active_mode output_enabled offboard_preparing thrust_setpoint_frd torque_setpoint_frd input_valid fault_flags validity_flags reset_count",
    E: "requested_mode active_mode event_sequence fault_flags reason",
    U: "arming_state failsafe pre_flight_checks_pass nav_state",
    L: "landed ground_contact",
    R: "roll pitch yaw throttle valid",
    I: "accelerometer_m_s2 gyro_rad accelerometer_clipping gyro_clipping accelerometer_timestamp_relative",
    "input_rc": "values channel_count rc_lost rc_failsafe",
    "estimator_status_flags": "cs_tilt_align cs_yaw_align cs_gnss_pos cs_in_air",
    "failsafe_flags": "local_position_invalid local_velocity_invalid attitude_invalid angular_velocity_invalid",
    "vehicle_local_position_setpoint": "x y z vx vy vz",
}


def short(name):
    return re.sub(r"_v\d+$", "", name.rsplit("/", 1)[-1])


def digest(path):
    h = hashlib.sha256()
    with path.open("rb") as f:
        for block in iter(lambda: f.read(1024 * 1024), b""):
            h.update(block)
    return h.hexdigest()


def verify(path):
    ledger = path / "SHA256SUMS.txt"
    verified = {}
    if ledger.exists():
        for line in ledger.read_text().splitlines():
            expected, name = line.split(maxsplit=1)
            target = (path / name).resolve()
            check(
                target.is_relative_to(path.resolve()) and target not in verified,
                "非法或重复清单路径 " + name,
            )
            check(target.is_file() and digest(target) == expected, "原件 SHA-256 不符 " + name)
            verified[target] = expected
    return verified


def jsonl(path):
    if not path.is_file():
        return []
    with path.open() as f:
        return [json.loads(line) for line in f if line.strip()]


def bag(path, receipts, problems):
    """Only the fixed schema can select a decoder. No plugin named by input is loaded."""
    from rclpy.serialization import deserialize_message

    topics.definitions()
    classes = topics.classes()
    dbs = sorted(
        path.glob("*.db3"),
        key=lambda p: (
            int(re.search(r"(\d+)\.db3$", p.name)[1]) if re.search(r"(\d+)\.db3$", p.name) else 0
        ),
    )
    check(dbs, "没有 SQLite3 rosbag 分卷")
    streams = defaultdict(lambda: defaultdict(list))
    count = 0
    metadata = path / "metadata.yaml"
    if metadata.exists():
        info = yaml.safe_load(metadata.read_text())["rosbag2_bagfile_information"]
        check(info["relative_file_paths"] == [p.name for p in dbs], "分卷缺失或顺序异常")
    else:
        problems.append("缺 rosbag 元数据")
    with ExitStack() as stack:
        side = None
        if receipts.exists():
            side = csv.DictReader(stack.enter_context(receipts.open(newline="")))
        else:
            problems.append("缺接收双钟，仅能使用 bag 时钟")
        last = None
        for db in dbs:
            check(
                not any(Path(str(db) + s).exists() for s in ("-wal", "-journal")),
                "未收尾的数据库，请先执行副本恢复",
            )
            with closing(
                sqlite3.connect(db.resolve().as_uri() + "?mode=ro&immutable=1", uri=True)
            ) as conn:
                check(conn.execute("PRAGMA integrity_check").fetchall() == [("ok",)], "数据库损坏")
                names = {}
                for i, name, kind, fmt in conn.execute(
                    "SELECT id,name,type,serialization_format FROM topics"
                ):
                    check(
                        topics.TOPICS.get(name) == kind and fmt == "cdr",
                        "不支持的消息或版本 " + name,
                    )
                    names[i] = name
                for i, ns, blob in conn.execute(
                    "SELECT topic_id,timestamp,data FROM messages ORDER BY id"
                ):
                    count += 1
                    name = names[i]
                    topic = short(name)
                    msg = deserialize_message(blob, classes[name])
                    r = streams[topic]
                    mono = ns
                    if side is not None:
                        receipt = next(side, None)
                        check(
                            receipt
                            and int(receipt["seq"]) == count
                            and receipt["topic"] == name
                            and int(receipt["wall_ns"]) == ns
                            and int(receipt["timestamp"]) == msg.timestamp,
                            "接收索引不匹配 #" + str(count),
                        )
                        if hasattr(msg, "timestamp_sample"):
                            check(
                                int(receipt["timestamp_sample"]) == msg.timestamp_sample,
                                "采样戳不匹配 #" + str(count),
                            )
                        mono = int(receipt["mono_ns"])
                    if last is not None:
                        check(mono >= last, "时间轴回退，需按单调时钟分段恢复")
                    last = mono
                    r["mono_ns"].append(mono)
                    r["wall_ns"].append(ns)
                    r["timestamp"].append(msg.timestamp)
                    if hasattr(msg, "timestamp_sample"):
                        r["timestamp_sample"].append(msg.timestamp_sample)
                    for k in FIELDS.get(topic, "").split():
                        if hasattr(msg, k):
                            r[k].append(getattr(msg, k))
        check(side is None or next(side, None) is None, "接收索引多于 bag")
    check(count, "空 bag")
    if metadata.exists():
        check(info["message_count"] == count, "分卷消息数与元数据不符")
    return {
        k: {name: np.asarray(values) for name, values in d.items()} for k, d in streams.items()
    }, dbs


def ulog(path):
    from pyulog import ULog

    wanted = set(FIELDS) | {M, "actuator_outputs", "esc_status", "vehicle_imu_status"}
    log = ULog(str(path), message_name_filter_list=list(wanted))
    info = dict(
        file=path.name,
        sha256=digest(path),
        corrupt=bool(log.file_corruption),
        dropouts_ms=[e.duration for e in log.dropouts],
        instances={},
        version=log.msg_info_dict.get("ver_sw"),
    )
    if not isinstance(info["version"], str):
        info["version"] = str(info["version"]) if info["version"] is not None else None
    streams = {}
    for d in log.data_list:
        if d.name not in wanted or not len(d.data["timestamp"]):
            continue
        info["instances"][f"{d.name}.{d.multi_id}"] = len(d.data["timestamp"])
        if d.multi_id and d.name != S:
            continue
        r = dict(d.data)
        for k in tuple(r):
            if k.endswith("[0]"):
                base = k[:-3]
                fields = [x for x in r if re.fullmatch(re.escape(base) + r"\[\d+\]", x)]
                if fields and all(f"{base}[{i}]" in r for i in range(len(fields))):
                    r[base] = np.column_stack([r[f"{base}[{i}]"] for i in range(len(fields))])
        r["timestamp"] = r["timestamp"].astype(np.int64)
        if d.name == S:
            # Identify the DDS instance by protocol, even if MAVLink occupies instance 0.
            if S in streams and np.count_nonzero(
                streams[S].get("source_protocol") == 2
            ) >= np.count_nonzero(r.get("source_protocol") == 2):
                continue
            info["timesync_instance"] = d.multi_id
        streams[d.name] = r
    check(streams, "ULog 未找到可分析的 uORB 流")
    return streams, info


def attachment(path):
    """Preserve identity, summarize param names/values and operator context."""
    text = path.read_text(encoding="utf-8-sig", errors="replace")
    try:
        values = json.loads(text)
    except ValueError:
        values = {}
        for line in text.splitlines():
            parts = line.split()
            if line.startswith("#") or len(parts) < 2:
                continue
            if len(parts) == 5 and parts[0].isdigit():
                values[parts[2]] = parts[3]
            elif len(parts) >= 2:
                values[parts[0].rstrip(":=")] = " ".join(parts[1:])
    return dict(
        file=path.name,
        sha256=digest(path),
        entries=len(values) if isinstance(values, (list, dict)) else None,
        preview=text[:2000],
        selected=(
            {
                k: values[k]
                for k in ("SER_TEL2_BAUD", "MPC_THR_HOVER", "MPC_THR_MAX", "MPC_THR_MIN")
                if k in values
            }
            if isinstance(values, dict)
            else {}
        ),
    )
