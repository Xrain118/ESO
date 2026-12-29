"""Descriptive checks. Keep input validity, control state and recording health separate."""

import json
from collections import Counter

import numpy as np

from .data import U, L, R, I, E, V, Q, W, F, T, A, B, M, S, H, PRIMARY, FIELDS, topics, short
from .phases import euler, runs, classify, position_ok
from .alignment import project


def percentiles(values):
    values = np.asarray(values)
    values = values[np.isfinite(values)]
    return (
        dict(zip(("p50", "p95", "p99", "max"), np.percentile(values, [50, 95, 99, 100])))
        if len(values)
        else None
    )


def spectrum(t, xyz):
    """Longest finite run. Hann amplitude spectrum, never interpolate across a gap."""
    ok = np.flatnonzero(np.all(np.isfinite(xyz), axis=1))
    if len(ok) < 64:
        return None
    dt = np.diff(t[ok])
    if not np.any(dt > 0):
        return None
    pieces = np.split(
        ok, np.flatnonzero((dt <= 0) | (dt > 2 * np.median(dt[dt > 0])) | (np.diff(ok) > 1)) + 1
    )
    ix = max(pieces, key=len)
    if len(ix) < 64:
        return None
    time = t[ix]
    step = np.median(np.diff(time))
    if (time[-1] - time[0]) / step > 5 * len(ix):
        return None
    grid = np.arange(time[0], time[-1], step)
    if len(grid) < 64:
        return None
    values = np.column_stack([np.interp(grid, time, v) for v in xyz[ix].T])
    window = np.hanning(len(grid))
    signal = (values - values.mean(axis=0)) * window[:, None]
    amp = 2 * abs(np.fft.rfft(signal, axis=0)) / sum(window)
    if len(grid) % 2 == 0:
        amp[-1] /= 2
    return np.fft.rfftfreq(len(grid), step)[1:], amp[1:]


def analyse(ros, ul, manifest, stats, events, quality):
    plots = []
    markers = []
    metrics = []
    primary = ros or ul
    is_ros = bool(ros)
    origin = min(int(d["mono_ns"][0]) for d in ros.values()) if ros else None
    if ul:
        start = min(int(d["timestamp"][0]) for d in ul.values())
        for d in ul.values():
            d["t"] = (d["timestamp"] - start) / 1e6
        quality["ulog"]["origin_us"] = start
    for d in ros.values():
        d["t"] = (d["mono_ns"] - origin) / 1e9
    length = max(float(np.max(d["t"])) for d in primary.values())
    reversed_clock = any(np.any(np.diff(d["t"]) < 0) for d in primary.values())
    if reversed_clock:
        quality["problems"].append("主时轴回退，禁用阶段识别")
    spans, hover = classify(primary, length) if not reversed_clock else ([], [])
    summary = dict(
        session_id=manifest.get("session_id", "未提供会话 ID"),
        source=manifest.get("source", "来源待核"),
        aircraft_id=manifest.get("aircraft_id"),
        duration_s=length,
        origin_mono_ns=origin,
        domain=(
            "接收单调时钟"
            if is_ros and quality["dual_clock"]
            else ("bag 时间" if is_ros else "ULog 启动时钟")
        ),
        phases=spans,
        hover=hover,
    )

    def event(t, kind, detail, end=None):
        markers.append((float(t), float(end) if end is not None else None, kind, str(detail)))

    def metric(title, value, unit="", source="主时轴"):
        if value is not None and np.isfinite(value):
            metrics.append((title, float(value), unit, source))

    def plot(title, unit, t, y, labels, kind="time", group="飞行状态"):
        y = np.asarray(y, dtype=float)
        if y.ndim == 1:
            y = y[:, None]
        if len(t) and np.any(np.isfinite(t) & np.any(np.isfinite(y), axis=1)):
            plots.append(
                dict(
                    title=title, unit=unit, t=t, y=y, labels=labels.split(), kind=kind, group=group
                )
            )

    def changes(d, key, title):
        if key in d:
            ix = np.flatnonzero(np.diff(d[key])) + 1
            metric(title + "变化", len(ix), "次")
            for i in ix:
                event(d["t"][i], title, d[key][i])

    for p in spans:
        event(p["start_s"], "阶段候选", p["phase"], p["end_s"])
    quality["topics"] = {}
    end = length
    if origin is not None and quality["dual_clock"] and manifest.get("end_mono_ns"):
        end = max(length, (manifest["end_mono_ns"] - origin) / 1e9)
    # A stream can go silent at the end of a session with no next frame to form an interval.
    # Use explicit recorder gap witnesses only. Do not infer landing or exact packet loss.
    trailing = {e["topic"]: e for e in events if e["kind"] == "gap" and e.get("topic")}
    link = "链路与记录"
    audit = "只读与估计"
    for name in topics.TOPICS:
        k = short(name)
        if k not in ros:
            continue
        d = ros[k]
        t = d["t"]
        dt = np.diff(t)
        _, hz, limit = topics.PX4.get(name.split("/")[-1], (None, 50 if k == H else None, None))
        threshold = max(0.25, 2.5 / (hz or 1))
        gaps = np.flatnonzero(dt > threshold) if k != E else []
        for i in gaps:
            event(t[i], "断流", k, t[i + 1])
        terminal = name in trailing and trailing[name].get("detail", {}).get("last_ns") == int(
            d["mono_ns"][-1]
        )
        if terminal:
            event(t[-1], "断流", k + "（结束前未恢复）", end)
        stamp = d["timestamp_sample"] if k in PRIMARY else d["timestamp"]
        seq = np.diff(stamp.astype(np.int64))
        report = dict(
            count=len(t),
            hz=(len(dt) / (t[-1] - t[0]) if t[-1] > t[0] else None),
            interval_ms=percentiles(dt * 1000),
            jitter_ms=dt.std() * 1000 if len(dt) > 1 else None,
            gaps=len(gaps) + int(terminal),
            open_gap=terminal,
            duplicates=int(sum(seq == 0)),
            regressions=int(sum(seq < 0)),
            zero=int(np.count_nonzero(stamp == 0)),
            suspected_skips=(
                int(np.sum(np.maximum(np.round(dt * hz) - 1, 0)[dt * hz > 1.8])) if hz else None
            ),
            nonfinite_fields={
                key: int(np.count_nonzero(~np.isfinite(v)))
                for key, v in d.items()
                if v.dtype.kind == "f" and not np.all(np.isfinite(v))
            },
        )
        if k not in (E, H) and quality["dual_clock"]:
            now = d["wall_ns"] // 1000
            age = np.where(stamp > 0, (now - stamp.astype(np.int64)) / 1000, np.nan)
            report.update(
                age_ms=percentiles(age),
                over=int(np.count_nonzero(age > limit)) if limit else None,
                future=int(np.count_nonzero((stamp > now) | (d["timestamp"] > now))),
                sample_after_publication=int(np.count_nonzero(stamp > d["timestamp"])),
            )
            if k in (V, W):
                plot("位置时龄" if k == V else "角速度时龄", "ms", t, age, "表观时龄", group=link)
                plot(
                    "位置接收间隔" if k == V else "角速度接收间隔",
                    "ms",
                    t[1:],
                    dt * 1000,
                    "间隔",
                    group=link,
                )
        quality["topics"][name] = report
    quality["missing_core"] = [x for x in topics.CORE if short(x) not in ros and x != topics.EVENT]
    quality["missing_optional"] = [
        x for x in topics.TOPICS if short(x) not in ros and x not in topics.CORE
    ]
    quality["safety_events"] = len(ros[E]["t"]) if E in ros else 0
    graphs = [e["detail"] for e in events if e["kind"] == "graph"]
    quality["graph_states"] = len(graphs)
    quality["graph_missing_eso"] = sum(
        g.get("nodes", []).count("/pregme_control") != 1 for g in graphs
    )

    def published(g, key):
        writers = g.get("publishers", {}).get(key, [])
        return (
            len(writers) == 1
            and writers[0].get("type") == topics.TOPICS[key]
            and writers[0].get("node") == "/pregme_control"
        )

    quality["status_publisher_seen"] = any(published(g, topics.STATUS) for g in graphs)
    quality["event_publisher_seen"] = any(published(g, topics.EVENT) for g in graphs)
    quality["endpoint_warnings"] = sum(e["kind"] == "endpoint_warning" for e in events)
    quality["unexpected_writer"] = max(
        sum(e["kind"] == "unexpected_writer" for e in events),
        sum(
            any(
                n.startswith("/fmu/in/") and endpoints
                for n, endpoints in g.get("publishers", {}).items()
            )
            for g in graphs
        ),
    )
    trust = [e for e in events if e["kind"] == "dds_trusted"]
    quality["dds_trust_changes"] = len(trust)
    if origin is not None and trust:
        for i, row in enumerate(trust):
            if not row["detail"]:
                a = (row["mono_ns"] - origin) / 1e9
                b = (trust[i + 1]["mono_ns"] - origin) / 1e9 if i + 1 < len(trust) else length
                if b > a:
                    event(a, "DDS 未建信或失信", "独立订阅视角", b)
    for e in events:
        if origin is not None and e["kind"] not in ("graph", "timesync"):
            event(
                (e["mono_ns"] - origin) / 1e9,
                e["kind"],
                (
                    e.get("topic", "") + " " + json.dumps(e.get("detail"), ensure_ascii=False)
                ).strip(),
            )
    for key in ("written", "overflow", "rmw_lost", "state", "reason", "graph_checks", "alarms"):
        quality[key] = manifest.get(key)
    if origin is not None:
        for name, d in ros.items():
            offset = d["wall_ns"] - d["mono_ns"]
            for j in np.flatnonzero(abs(np.diff(offset)) > 5000000):
                event(d["t"][j + 1], "墙钟偏移跳变", name)
    quality["decoded"] = sum(len(d["t"]) for d in ros.values())
    if is_ros and quality["decoded"] != quality["written"]:
        quality["problems"].append("封存计数缺失或与解码条数不同")
    if is_ros and quality["state"] != "COMPLETE":
        quality["problems"].append("未见完整收尾")
    if stats and origin is not None:
        t = np.array([(r["mono_ns"] - origin) / 1e9 for r in stats])
        for key, title, scale, unit in (
            ("cpu_pct", "采集进程 CPU", 1, "%"),
            ("rss_bytes", "常驻内存", 2**20, "MiB"),
            ("free_bytes", "剩余磁盘", 2**30, "GiB"),
            ("bytes_per_s", "数据文件增长", 1024, "KiB/s"),
            ("io_bytes_per_s", "进程写入量 · 含日志与索引", 2**20, "MiB/s"),
            ("queue_depth", "队列积压", 1, "条"),
            ("queue_peak", "队列峰值", 1, "条"),
            ("overflow", "队列溢出", 1, "条"),
            ("write_max_ms", "最长写耗时", 1, "ms"),
            ("lag_max_ms", "最大落盘延迟", 1, "ms"),
        ):
            v = np.array([r.get(key) for r in stats], float) / scale
            if np.isfinite(v).any():
                plot(title, unit, t, v, title.replace(" ", ""), group=link)
                metric(
                    title + ("最小" if key == "free_bytes" else "最大"),
                    np.nanmin(v) if key == "free_bytes" else np.nanmax(v),
                    unit,
                )
    if S in ros:
        d = ros[S]
        mask = d["source_protocol"] == 2
        for title, values in (
            ("DDS 往返时间", d["round_trip_time"]),
            ("DDS 偏移残差", d["observed_offset"] - d["estimated_offset"]),
        ):
            plot(title, "ms", d["t"][mask], values[mask] / 1000, "DDS", group=link)
            if mask.any():
                metric(title + "绝对峰值", np.max(np.abs(values[mask])) / 1000, "ms")
        if mask.any():
            base = int(d["estimated_offset"][mask][0])
            quality["offset_origin_us"] = base
            plot(
                "DDS 估计偏移相对首值",
                "ms",
                d["t"][mask],
                (d["estimated_offset"][mask] - base) / 1000,
                "相对偏移",
                group=link,
            )
    if E in ros:
        d = ros[E]
        quality["event_mode_violations"] = int(
            np.count_nonzero((d["requested_mode"] != 0) | (d["active_mode"] != 0))
        )
        quality["event_seq_breaks"] = int(np.count_nonzero(np.diff(d["event_sequence"]) != 1))
    if H in ros:
        d = ros[H]
        bad = np.logical_or.reduce(
            [
                d[k] != 0
                for k in ("active_mode", "requested_mode", "offboard_preparing", "output_enabled")
            ]
            + [np.any(d[k] != 0, axis=1) for k in ("thrust_setpoint_frd", "torque_setpoint_frd")]
        )
        quality["mode_violations"] = int(sum(bad))
        quality["faults"] = {str(k): v for k, v in Counter(d["fault_flags"].tolist()).items()}
        quality["input_invalid"] = int(sum(~d["input_valid"].astype(bool)))
        for val, _, _, a, b in runs(d["fault_flags"], d["t"]):
            if val:
                event(a, "ESO 故障", val, b)
        for key, title in (
            ("input_valid", "ESO 输入有效"),
            ("fault_flags", "ESO 故障位"),
            ("validity_flags", "ESO 有效位"),
        ):
            plot(title, "位值", d["t"], d[key], title.replace(" ", ""), group=audit)
        for bit, label in ((2, "位置故障位"), (32, "分配器故障位")):
            metric(label + " · 置位", np.count_nonzero(d["fault_flags"] & bit), "帧")
        metric("ESO 故障 34", quality["faults"].get("34", 0), "帧")
        metric("ESO 输入无效", quality["input_invalid"], "帧")
        changes(d, "reset_count", "ESO 复位计数")
    if U in primary:
        d = primary[U]
        changes(d, "arming_state", "解锁状态")
        changes(d, "nav_state", "导航模式")
        for k, title, bad in (
            ("pre_flight_checks_pass", "预检未通过", False),
            ("failsafe", "失效保护", True),
        ):
            if k in d:
                metric(title, np.count_nonzero(d[k] == bad), "帧")
                summary[k] = int(np.count_nonzero(d[k] == bad))
        plot("PX4 解锁状态", "枚举", d["t"], d["arming_state"], "上锁1/解锁2")
    if L in primary:
        d = primary[L]
        changes(d, "landed", "着陆标志")
        plot("着陆检测", "布尔", d["t"], d["landed"], "已着陆")
    if V in primary and set(FIELDS[V].split()[:10]) <= primary[V].keys():
        d = primary[V]
        good = position_ok(d)
        metric("位置或速度无效", np.count_nonzero(~good), "帧")
        for k in ("xy_reset_counter", "z_reset_counter", "vxy_reset_counter", "vz_reset_counter"):
            changes(d, k, k)
        pos = np.column_stack([d[k] for k in "xyz"]).astype(float)
        vel = np.column_stack([d["v" + k] for k in "xyz"]).astype(float)
        pos[~good] = np.nan
        vel[~good] = np.nan
        plot("三维轨迹", "m", d["t"], pos * [1, 1, -1], "北 东 高", "space")
        plot("水平航迹", "m", d["t"], pos[:, [1, 0]], "东 北", "xy")
        plot("高度", "m", d["t"], -pos[:, 2], "向上")
        plot("垂向速度", "m/s", d["t"], -vel[:, 2], "向上")
        plot("位置 · NED", "m", d["t"], pos, "北 东 下")
        plot("速度 · NED", "m/s", d["t"], vel, "北 东 下")
        plot("位置与速度有效性", "布尔", d["t"], good, "四项有效且有限", group=audit)
        if good.any():
            metric("有效位置最大高度", -min(pos[good, 2]), "m")
    if Q in primary:
        d = primary[Q]
        plot("欧拉角 · ZYX", "°", d["t"], euler(d["q"]), "横滚 俯仰 偏航")
        changes(d, "quat_reset_counter", "四元数重置")
    for key, title, unit in (
        (W, "角速度 · FRD", "rad/s"),
        (F, "原生推力指令", "归一化"),
        (T, "原生力矩指令", "归一化"),
    ):
        if key in primary:
            d = primary[key]
            plot(title, unit, d["t"], d["xyz"], "X Y Z")
    for k, key, title, unit in (
        (W, "xyz", "角速度振荡", "rad/s"),
        (I, "accelerometer_m_s2", "加速度振动", "m/s²"),
    ):
        if k in primary:
            d = primary[k]
            a = d[key].astype(float)
            if k == I:
                if "accelerometer_timestamp_relative" in d:
                    a[d["accelerometer_timestamp_relative"] == 2147483647] = np.nan
                plot("机体比力 · FRD", unit, d["t"], a, "X Y Z")
                for field in ("accelerometer_clipping", "gyro_clipping"):
                    if field in d:
                        metric(field + " 非零", np.count_nonzero(d[field]), "帧")
            native = d.get("timestamp_sample", d["timestamp"]).astype(np.int64)
            if k == I and "accelerometer_timestamp_relative" in d:
                native = native + d["accelerometer_timestamp_relative"]
            spec = spectrum(native / 1e6, a)
            if spec:
                freq, amp = spec
                plot(title + " · 幅度谱", unit, freq, amp, "X Y Z", "freq")
                if np.max(amp) > 1e-7:
                    metric(title + "主峰", freq[np.argmax(amp.max(axis=1))], "Hz")
    if R in primary:
        d = primary[R]
        sticks = np.column_stack([d[k] for k in ("roll", "pitch", "yaw", "throttle")]).astype(float)
        sticks[~d["valid"].astype(bool)] = np.nan
        plot("遥控输入", "归一化", d["t"], sticks, "横滚 俯仰 偏航 油门")
        if W in primary:
            # At most 50 ms old. Correlation is descriptive, not a transfer function.
            w = primary[W]
            j = np.searchsorted(w["t"], d["t"], "right") - 1
            for i, axis in enumerate("XYZ"):
                rate = w["xyz"][j, i]
                mask = (
                    (j >= 0)
                    & (d["t"] - w["t"][j] <= 0.05)
                    & np.isfinite(sticks[:, i])
                    & np.isfinite(rate)
                )
                x, y = sticks[mask, i], rate[mask]
                if len(x) > 8 and np.std(x) > 1e-5 and np.std(y) > 1e-5:
                    metric("遥控与角速度 " + axis + " 同时相关", np.corrcoef(x, y)[0, 1])
    if "input_rc" in primary:
        d = primary["input_rc"]
        rc = d["values"][:, :4].astype(float)
        rc[np.arange(rc.shape[1]) >= d["channel_count"][:, None]] = np.nan
        plot("接收机脉宽", "μs", d["t"], rc, "CH1 CH2 CH3 CH4")
        for k in ("rc_lost", "rc_failsafe"):
            if k in d:
                metric(k, np.count_nonzero(d[k]), "帧")
    if A in primary:
        d = primary[A]
        for key, title in (("thrust", "推力"), ("torque", "力矩")):
            v = d[key + "_setpoint_achieved"]
            metric("分配器" + title + "未达成", np.count_nonzero(v == 0), "帧")
            plot(title + "分配未达成", "布尔", d["t"], v == 0, "未达成", group=audit)
            if "unallocated_" + key in d:
                plot(
                    "未分配" + title,
                    "归一化",
                    d["t"],
                    d["unallocated_" + key],
                    "X Y Z",
                    group=audit,
                )
        if "actuator_saturation" in d:
            sat = np.any(d["actuator_saturation"] != 0, axis=1)
            metric("分配器报告饱和", sum(sat), "帧")
            plot("执行器饱和报告", "布尔", d["t"], sat, "任意通道", group=audit)
        for key in ("motor_stop_mask", "handled_motor_failure_mask"):
            if key in d:
                metric(key + " 非零", np.count_nonzero(d[key]), "帧")
    for key in ("estimator_status_flags", "failsafe_flags"):
        if key in primary:
            d = primary[key]
            for k in FIELDS[key].split():
                if k in d:
                    metric(k + " 置位", np.count_nonzero(d[k]), "帧")
                    changes(d, k, k)
    if B in primary:
        d = primary[B]
        for k, name, unit in (
            ("voltage_v", "电池电压", "V"),
            ("current_a", "电池电流", "A"),
            ("remaining", "电池余量", "%"),
        ):
            v = d[k].astype(float)
            if "connected" in d:
                v[~d["connected"].astype(bool)] = np.nan
            if k == "remaining":
                v[(v < 0) | (v > 1)] = np.nan
                v *= 100
            elif k == "voltage_v":
                v[v <= 0] = np.nan
            else:
                v[v == -1] = np.nan
            plot(name, unit, d["t"], v, name)
            if np.isfinite(v).any():
                metric(name + "最小", np.nanmin(v), unit)
    for key, field, title, unit in (
        (M, "control", "电机指令", "归一化"),
        ("actuator_outputs", "output", "驱动输出", "原生量纲"),
    ):
        if key in ul and field in ul[key]:
            d = ul[key]
            v = d[field][:, :4].astype(float)
            if "noutputs" in d:
                v[np.arange(v.shape[1]) >= d["noutputs"][:, None]] = np.nan
            plot(
                "ULog · " + title,
                unit,
                d["t"],
                v,
                "1 2 3 4",
                "ulog" if is_ros else "time",
                "动力补充",
            )
            if key == M:
                if np.isfinite(v).any():
                    metric(
                        "电机指令绝对值 ≥ 0.99",
                        np.count_nonzero(np.any(abs(v) >= 0.99, axis=1)),
                        "帧",
                        "ULog",
                    )
            if is_ros:
                mapped = project(d["timestamp"], quality["alignment"], origin)
                plot("时钟映射 · " + title, unit, mapped, v, "1 2 3 4", group="动力补充")
    if "vehicle_imu_status" in ul:
        d = ul["vehicle_imu_status"]
        for key in ("accel_vibration_metric", "gyro_vibration_metric", "gyro_coning_vibration"):
            if key in d:
                plot(
                    "ULog · " + key,
                    "原生值",
                    d["t"],
                    d[key],
                    "振动",
                    "ulog" if is_ros else "time",
                    "动力补充",
                )
    if "esc_status" in ul:
        d = ul["esc_status"]
        fields = [k for k in d if k.endswith(".esc_rpm")][:4]
        if fields:
            plot(
                "ULog · ESC 转速",
                "rpm",
                d["t"],
                np.column_stack([d[k] for k in fields]),
                "1 2 3 4",
                "ulog" if is_ros else "time",
                "动力补充",
            )
    quality["hover_count"] = len(hover)
    for i, s in enumerate(hover, 1):
        for key, label, unit in (
            ("drift_m", "水平首尾漂移", "m"),
            ("altitude_std_m", "高度标准差", "m"),
            ("up_command_p50", "向上推力指令中位", "归一化"),
            ("nominal_headroom", "标称指令余量", "归一化"),
        ):
            metric(f"悬停 {i} · " + label, s.get(key), unit)
    quality["readonly"] = "证据不足"
    if any(
        quality.get(k)
        for k in ("mode_violations", "event_mode_violations", "unexpected_writer", "alarms")
    ):
        quality["readonly"] = "发现告警"
    elif (
        "mode_violations" in quality
        and quality["graph_checks"]
        and graphs
        and quality["status_publisher_seen"]
        and quality["event_publisher_seen"]
        and not quality["endpoint_warnings"]
        and not quality["graph_missing_eso"]
        and not quality.get("event_seq_breaks")
        and not quality["problems"]
    ):
        quality["readonly"] = "抽查未见异常"
    quality["mode1"] = "仅供输入回放研究，缺同进程逐事件证据、真实标定和独立外扰真值"
    if (
        quality["readonly"] != "抽查未见异常"
        or quality["missing_core"]
        or quality["problems"]
        or quality["overflow"]
        or quality["rmw_lost"]
    ):
        quality["mode1"] = "原始输入覆盖或完整性不足。" + quality["mode1"]
    summary["metrics"] = metrics
    summary["plot_count"] = len(plots)
    return summary, sorted(markers, key=lambda row: row[0]), plots
