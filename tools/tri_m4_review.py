#!/usr/bin/env python3
"""只读核对已关闭的 M4 探针录包。运行 python3 -m tools.tri_m4_review 证据目录。"""

import csv
import json
from pathlib import Path
import sqlite3
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
import yaml

from .pregme_reference.equations import load_paper_default
from .pregme_reference.tri import PositionSegments, Reference, native_inputs
from .tri_m4_probe import ESO, OUT, STATUS, TOPICS, Status


def read_bag(root):
    info = yaml.safe_load((root / "bag/metadata.yaml").read_text())["rosbag2_bagfile_information"]
    path, = (root / "bag").glob("*.db3")
    db = sqlite3.connect(path.resolve().as_uri()+"?mode=ro&immutable=1", uri=True)
    assert db.execute("PRAGMA integrity_check").fetchone() == ("ok",)
    data, sizes = {}, {}
    for key, name, kind in db.execute("SELECT id,name,type FROM topics"):
        cls = get_message(kind)
        data[name], sizes[name] = [], []
        for blob, in db.execute("SELECT data FROM messages WHERE topic_id=? ORDER BY id", (key,)):
            sizes[name].append(len(blob))
            data[name].append(deserialize_message(blob, cls))
    db.close()
    counts = {k: len(v) for k, v in data.items()}
    assert sum(counts.values()) == info["message_count"]
    assert counts == {t["topic_metadata"]["name"]: t["message_count"]
                      for t in info["topics_with_message_count"]}
    assert all(counts.values()) and len(counts) == 12 and TOPICS.keys() <= counts.keys()
    return data, sizes, dict(counts=counts, bag_Bps=path.stat().st_size*1e9/info["duration"]["nanoseconds"])


def review(root):
    with (root / "phases.csv").open() as f:
        phases = {p["phase"]: p for p in csv.DictReader(f)}
    data, sizes, stats = read_bag(root)
    inputs = {k[len(OUT):]: v for k, v in data.items() if k.startswith(OUT)}
    assert len(inputs) == 8
    statuses, events = data[STATUS], data[ESO+"safety_event"]
    assert all(s.active_mode < 2 and not (s.algorithm_ready or s.output_enabled or
               s.attitude_eso_timestamp_sample or any(s.thrust_setpoint_frd) or
               any(s.torque_setpoint_frd)) for s in statuses)
    assert all(b.event_sequence == a.event_sequence+1 for a, b in zip(events, events[1:]))
    assert all(not (m.position_eso_timestamp_sample or any(m.position_eso_disturbance_hat_ned_m_s2)
                    or any(m.thrust_demand_ned_n) or any(m.position_envelope_margin_m))
               for m in statuses if m.active_mode == 0 or not m.input_valid)
    assert all(np.isnan([*m.torque_frd_nm, *m.position_known_input_ned_m_s2]).all()
               for m in data[ESO+"tri_input"] if not m.input_valid)
    with (root / "events.csv").open("w") as f:
        writer = csv.writer(f)
        writer.writerow(["sequence", "timestamp", "sample", "source", "mode", "flags", "reset", "reason"])
        for e in events:
            writer.writerow([e.event_sequence, e.timestamp, e.timestamp_sample, e.source,
                             e.active_mode, e.fault_flags, e.reset_count, e.reason])
    streams = {}
    for name, key in (("local_position", "timestamp_sample"), ("torque_setpoint", "timestamp_sample"),
                      ("thrust_setpoint", "timestamp_sample"), ("local_position_setpoint", "timestamp")):
        stream = [m for m in inputs["vehicle_"+name] if m.timestamp < int(phases["atomic"]["first_s"])]
        streams[name] = {getattr(m, key): m for m in stream}
        assert len(streams[name]) == len(stream) == 7200, name

    def select(label):
        p = phases[label]
        return [m for m in statuses if int(p["first_s"]) <= m.timestamp <= int(p["last_s"])]

    def controls(s):
        return np.array([*streams["torque_setpoint"][s].xyz, *streams["thrust_setpoint"][s].xyz])

    pairs = []
    for mode, label in enumerate(("native", "shadow")):
        rows = select(label)
        p = phases[label]
        assert rows and all(m.active_mode == mode and m.requested_mode == mode for m in rows)
        interval = np.array([m.shadow_status_interval_ns for m in rows])*1e-6
        error = np.abs(interval-20.)
        dt = (int(p["end_ns"])-int(p["start_ns"]))*1e-9
        cpu = (float(p["cpu_end"])-float(p["cpu_start"]))*100/dt
        valid = sum(m.input_valid and m.validity_flags == 255 and not m.fault_flags
                    and (not mode or m.position_eso_status == 1) for m in rows)
        stats[label] = dict(cpu=cpu, dt=dt, frames=len(rows), valid=valid,
                            p99_ms=float(np.percentile(error, 99)), max_ms=float(error.max()),
                            over_2ms=int(sum(error >= 2)), max_interval_ms=float(interval.max()),
                            over_40ms=int(sum(interval >= 40)))
        start = int(p["first_s"])
        pairs.append([controls(start+5000+i*10000) for i in range(1000)])
    pairs = np.array(pairs, dtype="<f4")
    pairs.tofile(root / "paired.bin")
    assert pairs[0].tobytes() == pairs[1].tobytes()
    stats["max_frame_bytes"] = {k: max(sizes[k]) for k in TOPICS}
    stats["diagnostic_Bps"] = 50 * sum(stats["max_frame_bytes"].values())
    stats["status_Bps"] = 50 * max(sizes[STATUS])
    print(stats, flush=True)
    # 从首个有效计数反推初始 S，要求整段 100 Hz 无缺拍，不能以状态频率积分。
    rows = select("shadow")
    assert all(m.position_eso_timestamp_sample and m.position_eso_dt_s == .01
               and m.position_eso_thrust_timestamp_sample == m.position_eso_timestamp_sample-5000
               and not m.position_eso_attitude_timestamp_sample and m.attitude_eso_status == 7
               and np.isnan(m.native_thrust_setpoint_frd).all() for m in rows)
    start, = {m.position_eso_timestamp_sample-10000*m.eso_update_count for m in rows}
    assert int(phases["init"]["first_s"]) <= start < int(phases["shadow"]["first_s"])
    segments = PositionSegments(load_paper_default())
    expected, history = {}, []
    for s in range(start, max(m.position_eso_timestamp_sample for m in rows)+1, 10000):
        t = s-5000
        x, r = streams["local_position"][s], streams["local_position_setpoint"][t]
        ref = Reference(t, np.array([r.x, r.y, r.z]), np.array([r.vx, r.vy, r.vz]),
                        r.acceleration, r.yaw, r.yawspeed)
        u = controls(t)
        result = segments.update(s, ref, [x.x, x.y, x.z], [x.vx, x.vy, x.vz], u[3:], u[:3])
        v = result.values
        assert v and result.status == ("initialized" if s == start else "integrated")
        expected[s] = np.r_[v["h_ned_m_s"], v["innovation_ned_m_s"], v["disturbance_hat_ned_m_s2"],
                            v["rho_m"]-abs(v["error_m"]), -v["t_vec_ned_n"]]
        history.append(np.r_[s, t, v["beta_m"], v["sliding_m_s"], expected[s]])
    np.savetxt(root/"reference.csv", history, delimiter=",",
               header="S,T,beta[3],sliding[3],h[3],innovation[3],delta[3],margin[3],force[3]")
    measured = np.array([[*m.position_eso_h_v_ned_m_s, *m.position_eso_innovation_ned_m_s,
                          *m.position_eso_disturbance_hat_ned_m_s2, *m.position_envelope_margin_m,
                          *m.thrust_demand_ned_n] for m in rows])
    ref = np.array([expected[m.position_eso_timestamp_sample] for m in rows])
    error = abs(measured-ref)
    stats["max_errors"] = error.reshape(len(rows), 5, 3).max(axis=(0, 2)).tolist()
    stats["init_sample"] = start
    stats["comparisons"] = int(error.size)
    stats["min_margin"] = float(measured[:, 9:12].min())
    stats["max_abs_estimate"] = abs(measured[:, 6:9]).max(axis=0).tolist()
    tri = [m for m in data[ESO+"tri_input"] if 13000000 <= m.timestamp < 73000000]
    assert len(tri) == len(rows)
    for m, s in zip(tri, rows):
        assert m.input_valid and m.timestamp == s.timestamp
        accel, torque = native_inputs(m.native_thrust_setpoint_ned, s.native_torque_setpoint_frd)
        np.testing.assert_allclose([m.position_known_input_ned_m_s2, m.torque_frd_nm],
                                   [accel, torque], atol=1e-5, rtol=1e-6)
    t = np.array([m.position_eso_timestamp_sample for m in rows])
    j = np.array([m.shadow_status_interval_ns for m in rows])*1e-6-20
    np.savetxt(root/"observed.csv", np.column_stack([t, j, measured, error]), delimiter=",",
               header="S,jitter_ms,h[3],innovation[3],delta[3],margin[3],force[3],abs_error[15]")
    fig, axes = plt.subplots(3, 1, figsize=(10, 7), sharex=True, layout="constrained")
    for i, axis in enumerate("NED"):
        axes[0].plot((t-t[0])/1e6, ref[:, i+6], label=axis)
        axes[0].plot((t-t[0])/1e6, measured[:, i+6], "k.", ms=2, markevery=30)
    axes[0].legend(ncol=3)
    axes[0].set_ylabel("Delta (m/s²)")
    axes[0].set_title("Tri M4 | synthetic NED | M2 reference and ROS samples (dots)")
    axes[1].plot((t-t[0])/1e6, error[:, 6:9])
    axes[1].set_ylabel("|Delta error| (m/s²)")
    axes[2].plot((t-t[0])/1e6, j, lw=.7)
    for limit in (-2, 2):
        axes[2].axhline(limit, ls="--", color="red")
    axes[2].set_ylabel("Interval − 20 ms (ms)")
    axes[2].set_xlabel("Shadow time (s)")
    fig.savefig(root/"comparison.png", dpi=150)
    fig.savefig(root/"comparison.svg")
    print(json.dumps(stats, indent=2))
    (root/"metrics.json").write_text(json.dumps(stats, indent=2)+"\n")
    assert np.all(error <= 1e-5+1e-6*abs(ref))
    assert stats["min_margin"] > 0
    assert stats["bag_Bps"] < 1e6 and stats["diagnostic_Bps"] < 50000
    for name in ("native", "shadow"):
        m = stats[name]
        assert m["valid"] > .8*m["frames"] and m["cpu"] < 20 and m["p99_ms"] < 2
    assert stats["shadow"]["dt"] >= 60 and stats["native"]["dt"] >= 10


if __name__ == "__main__":
    if not __debug__:
        raise SystemExit("必须启用断言")
    review(Path(sys.argv[1]))
