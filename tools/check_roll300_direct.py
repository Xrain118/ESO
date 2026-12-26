#!/usr/bin/env python3
"""只读 PX4 ULog 和影子录包，调用同一套已安装 C++ 六轴候选实现。"""
import argparse
import csv
import hashlib
import io
import json
from pathlib import Path
import site
import sqlite3
import subprocess
import sys

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "build/roll300_checks"
PROFILE = "dragonfly_roll300_frd_v1"
CUTOFF_HZ = 20.0  # a74384f FullControlConfig 工程值，非论文参数。
AXES = ("u_fx", "u_fy", "u_fz", "u_tx", "u_ty", "u_tz")


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def compile_driver():
    exe = OUT / "roll300_direct"
    exe.parent.mkdir(exist_ok=True, parents=True)
    subprocess.run([
        "g++", "-std=c++17", "-O1", "-Wall", "-Wextra", "-Wpedantic", "-I/usr/include/eigen3",
        "-Iinstall/pregme_control/include", "-Iinstall/pregme_core/include",
        "tools/roll300_direct.cpp", "install/pregme_control/lib/libpregme_shadow.a",
        "install/pregme_core/lib/libpregme_core.a", "-lyaml-cpp", "-lcrypto", "-o", str(exe),
    ], cwd=ROOT, check=True)
    return exe


def statuses(path, start, end, sha):
    from eso_interfaces.msg import PregmeStatus
    from rclpy.serialization import deserialize_message
    db = sqlite3.connect(path.resolve().as_uri() + "?mode=ro", uri=True)
    try:
        rows = db.execute("SELECT data FROM messages JOIN topics ON messages.topic_id=topics.id "
                          "WHERE topics.name='/eso/pregme/status' ORDER BY messages.id")
        for data, in rows:
            m = deserialize_message(data, PregmeStatus)
            if (m.active_mode != 1 or m.requested_mode != 1 or m.output_enabled
                    or m.fixture_id != PROFILE or m.parameter_set_sha256 != sha):
                raise ValueError("模式、输出或影子身份异常")
            if start <= m.timestamp <= end:
                if (not m.input_valid or m.fault_flags or m.validity_flags != 255 or
                        m.position_eso_status != 1 or m.attitude_eso_status != 1 or
                        m.position_eso_timestamp_sample != m.local_position_timestamp_sample or
                        m.attitude_eso_timestamp_sample != m.angular_velocity_timestamp_sample):
                    raise ValueError(f"影子状态无效或测量和估计未配对 {m.timestamp}")
                yield m
    finally:
        db.close()


def read_references(path, start, end, model):
    # 系统 NumPy 和 ROS 消息依赖保持不变，兼容仅用户目录安装的 pyulog。
    sys.path.append(site.getusersitepackages())
    try:
        from pyulog import ULog
    finally:
        sys.path.pop()
    log = ULog(str(path), message_name_filter_list=["vehicle_attitude_setpoint", "trajectory_setpoint"])
    expected = {"DF_EN": 1, "CA_METHOD": 3, "UXRCE_DDS_SYNCT": 0, "CA_ROTOR_COUNT": 6,
                "CA_AIRFRAME": 16, **{k: float(np.float32(v)) for k, v in model.items() if k.startswith("DF_")}}
    if (log.msg_info_dict["ver_hw"] != "PX4_SITL" or
            log.msg_info_dict["ver_sw"] != "54f0455ffcd755534539a7cf33a09a20bf71d29d" or
            any(log.initial_parameters[k] != v for k, v in expected.items()) or
            any(k in expected for _, k, _ in log.changed_parameters)):
        raise ValueError("飞控版本或仿真标定不符")
    traj = log.get_dataset("trajectory_setpoint").data
    pos = np.column_stack([traj[f"position[{i}]"] for i in range(3)])
    # 定点命令只给出位置。要求在机动前已有相同目标，禁止把变化轨迹当静止目标。
    ts = traj["timestamp"].astype(np.int64)
    keep = (ts >= start - 500000) & (ts <= end)
    ts, pos = ts[keep], pos[keep]
    if (len(ts) < 2 or ts[0] > start or np.max(np.diff(np.r_[ts, end])) > 500000 or
            not np.isfinite(pos).all() or not (pos == pos[0]).all()):
        raise ValueError("缺少覆盖整个机动的定点参考")
    q = log.get_dataset("vehicle_attitude_setpoint").data
    t = q["timestamp"].astype(np.int64)
    keep = (t >= start - 1000000) & (t <= end)
    t = t[keep]
    ref = np.column_stack([q[f"q_d[{i}]"] for i in range(4)])[keep]
    if len(t) < 3 or not np.all(np.diff(t) > 0) or not np.isfinite(ref).all():
        raise ValueError("期望姿态缺失或时间倒退")
    return t, ref, pos[0], log.initial_parameters["SDLOG_PROFILE"]


def frame_stream(messages, start, t, ref, point, limit):
    rows = io.StringIO()
    cursor = 0
    previous = np.zeros(4, dtype=np.int64)
    worst = 0
    for m in messages:
        stamps = np.array([m.timestamp, m.local_position_timestamp_sample, m.attitude_timestamp_sample,
                           m.angular_velocity_timestamp_sample], dtype=np.int64)
        if np.any(stamps < previous) or stamps[0] == previous[0] or np.ptp(stamps) > limit:
            raise ValueError("状态时间戳倒退、重复或跨通道偏差过大")
        worst = max(worst, int(np.ptp(stamps)))
        previous = stamps
        if not np.array_equal(m.reference_position_ned, point):
            raise ValueError("位置参考与飞控记录不符")
        while cursor < len(t) and t[cursor] <= m.attitude_timestamp_sample:
            print("Q", int(t[cursor]), *ref[cursor].astype(float).tolist(), file=rows)
            cursor += 1
        if cursor < 3 or m.attitude_timestamp_sample - t[cursor - 1] > limit:
            raise ValueError("无足够的因果姿态参考")
        v = np.r_[m.attitude_wxyz, np.array(m.position_ned, dtype=float) - point, m.velocity_ned,
                  m.angular_velocity_frd, m.position_eso_disturbance_hat_ned_m_s2,
                  m.attitude_eso_disturbance_hat_frd_rad_s2]
        if not np.isfinite(v).all():
            raise ValueError("状态非有限")
        print("S", m.timestamp, (m.timestamp - start) * 1e-6, *stamps[1:3], *v.tolist(), file=rows)
    print("E", file=rows)
    return rows.getvalue(), worst


def summarize(text):
    reader = csv.DictReader(io.StringIO(text))
    data = np.array([[float(x) for x in r.values()] for r in reader])
    if not np.isfinite(data).all() or len(data) < 2:
        raise ValueError("候选缺少有效数据")
    x = dict(zip(reader.fieldnames, data.T))
    u = np.column_stack([x[key] for key in AXES])
    p, q = x["position_margin_m"], x["attitude_margin"]
    outside = np.any(np.abs(u) > 1., axis=1)
    inside = (p > 0.) & (q > 0.)
    peaks = np.argmax(np.abs(u), axis=0)
    return dict(frames=len(data), max_reference_age_ms=float(np.max(x["reference_age_ms"])),
                relative_attitude_peak_deg=float(np.max(x["attitude_error_deg"])),
                relative_attitude_rms_deg=float(np.sqrt(np.mean(x["attitude_error_deg"] ** 2))),
                position_min_margin_m=float(p.min()), position_outside_frames=int(np.sum(p <= 0)),
                attitude_min_margin=float(q.min()), attitude_outside_frames=int(np.sum(q <= 0)),
                normalized_max_abs=dict(zip(AXES, np.max(np.abs(u), axis=0).tolist())),
                normalized_max_abs_time_s=dict(zip(AXES, x["roll_s"][peaks].tolist())),
                normalized_max_abs_inside_envelopes=(
                    dict(zip(AXES, np.max(np.abs(u[inside]), axis=0).tolist())) if inside.any() else None),
                outside_unit_frames=int(np.sum(outside)),
                diagnostic_only_frames=int(np.sum((p <= 0) | (q <= 0) | outside)))


def check(run, exe):
    manifest = json.loads((run / "shadow_manifest.json").read_text())
    metrics = json.loads((run / "shadow_metrics.json").read_text())
    if (manifest["profile"] != PROFILE or not metrics["passed"] or metrics["duration_s"] != 100.
            or (run / "failure.txt").exists()):
        raise ValueError("仅接受完整通过原生和影子验收的大横滚仿真")
    sha = manifest["parameter_set_sha256"]
    cfg = yaml.safe_load((ROOT / "config/shadow_dragonfly_roll300.yaml").read_text())
    if cfg["pregme_control"]["ros__parameters"]["shadow"]["parameter_set_sha256"] != sha:
        raise ValueError("影子摘要与当前 roll300 配置不符")
    model = yaml.safe_load((ROOT / "config" / f"{PROFILE}.yaml").read_text())
    start = metrics["roll_start_us"]
    timing = json.loads((run / "events.json").read_text())
    if start != timing["flight_start_us"] + round(timing["experiment_start"] * 1.e6):
        raise ValueError("时间窗口与独立场景记录不符")
    end = start + 100000000
    ulog, = (run / "px4").rglob("*.ulg")
    bag, = (run / "shadow_bag").glob("*.db3")
    t, q, point, profile = read_references(ulog, start, end, model)
    msgs = list(statuses(bag, start, end, sha))
    gaps = np.diff([start, *(m.timestamp for m in msgs), end])
    if len(msgs) != metrics["roll_status"]["samples"] or gaps.max() > 150000:
        raise ValueError("影子记录不完整")
    stream, skew = frame_stream(msgs, start, t, q, point, model["match_tolerance_ms"] * 1000)
    text = subprocess.run([str(exe), str(ROOT / "config"), sha, str(CUTOFF_HZ)],
                          input=stream, capture_output=True, text=True)
    if text.returncode:
        raise ValueError(text.stderr.strip())
    info = summarize(text.stdout)
    if info["frames"] != len(msgs):
        raise ValueError("求值帧数不一致")
    dt = np.diff(t) * 1.e-6
    info.update(roll_start_us=start, max_status_skew_ms=skew/1000., profile=PROFILE,
                parameter_set_sha256=sha, sdlog_profile=int(profile), derivative_cutoff_hz=CUTOFF_HZ,
                qd_average_hz=1./float(dt.mean()), qd_max_gap_ms=round(1000.*float(dt.max()), 3),
                qd_undersampled=bool(np.any(dt >= .5 / CUTOFF_HZ)),
                qd_gaps_at_or_above_nyquist_limit=int(np.sum(dt >= .5 / CUTOFF_HZ)),
                input_sha256=dict(ulog=digest(ulog), bag=digest(bag)),
                csv_sha256=hashlib.sha256(text.stdout.encode()).hexdigest(),
                offline_only=True, control_enabled=False)
    target = OUT / run.name
    target.mkdir(exist_ok=True)
    (target / "direct.csv").write_text(text.stdout)
    (target / "direct.json").write_text(json.dumps(info, indent=2, allow_nan=False) + "\n")
    print(run.name, json.dumps(info, ensure_ascii=False))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", nargs="+", type=Path)
    args = parser.parse_args()
    binary = compile_driver()
    for directory in args.runs:
        check(directory.resolve(), binary)
