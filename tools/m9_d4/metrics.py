"""Measured status endpoints only. Split gaps before resampling for PSD."""

from .contract import A, CHANNELS, F, H, IE, NA, P, Q, S, T, TOPICS, V, W, check, csv_rows, np


def split(t):
    dt = np.diff(t)
    positive = dt[dt > 0]
    if not len(positive):
        return [slice(0, 1)]
    edges = np.r_[
        0, np.flatnonzero((dt <= 0) | (dt > np.median(positive) * P["gap_periods"])) + 1, len(t)
    ]
    return [slice(a, b) for a, b in zip(edges, edges[1:])]


def spectrum(t, y):
    seg = max(split(t), key=lambda s: s.stop - s.start)
    t = t[seg]
    if len(t) < P["spectrum_n"]:
        return {"reason": "连续段不足 64 点"}
    grid = np.linspace(t[0], t[-1], len(t))
    fs = (len(t) - 1) / (t[-1] - t[0])
    data = np.stack([np.interp(grid, t, x) for x in y[seg].T], axis=1)
    win = np.hanning(len(t))
    f = np.fft.rfftfreq(len(t), 1 / fs)
    power = abs(np.fft.rfft((data - data.mean(0)) * win[:, None], axis=0)) ** 2 / (fs * (win @ win))
    power[1 : len(power) if len(t) % 2 else -1] *= 2
    peaks = f[1 + power[1:].argmax(0)]
    return dict(
        segment=[t[0], t[-1]],
        fs=fs,
        hz=f,
        psd=power,
        peak_hz=[v if s > 0 else None for v, s in zip(peaks, power[1:].max(0))],
        hf_rms=np.sqrt(power[f >= 0.3 * fs].sum(0) * fs / len(t)),
    )


def corr(x, y):
    if len(x) >= 8 and np.std(x) > 1e-12 and np.std(y) > 1e-12:
        return float(np.corrcoef(x, y)[0, 1])


def stats(t, x, steady=False):
    x = np.c_[x, np.linalg.norm(x, axis=1)]
    tt = t - t.mean()
    return dict(
        mean=x.mean(0),
        std=x.std(0),
        rms=np.sqrt((x * x).mean(0)),
        p50_95_99_max=np.percentile(abs(x), [50, 95, 99, 100], axis=0),
        ptp=np.ptp(x, axis=0),
        steady_bias=x.mean(0) if steady else None,
        slope_per_s=tt @ x / (tt @ tt) if tt @ tt > 0 else None,
        cross=[[corr(u, v) for v in x.T[:3]] for u in x.T[:3]],
    )


def auto(a):
    if a.kind in ("D3", "D2"):
        return
    state = {}
    runs = {}
    last_ground = last_air = None
    last = {}

    def finish(key):
        start, why = runs.pop(key)
        stop = last[key]
        if stop - start >= P["min_s"]:
            a.windows.append((key, start, stop, why))

    for r in a.rows:
        k = r["topic"]
        t = r["timestamp"] / 1e6
        if k not in TOPICS + ("vehicle_land_detected",):
            continue
        state[k] = r

        def mark(key, condition, why="自动候选"):
            if key in runs and (not condition or t < last[key] or t - last[key] > 0.75):
                finish(key)
            if condition and key not in runs:
                runs[key] = (t, why)
            last[key] = t

        def threshold(key, field):
            return P[field] * (P["exit_ratio"] if key in runs else 1)

        if k == H:
            for j in (0, 1):
                mark("Mode " + str(j), r.get("active_mode") == j, "诊断模式")
            mark("通信初始化", r.get("reason") == "dds_time_untrusted")
        if k == A:
            mark(
                "分配未达成",
                any(r.get(f, 1) == 0 for f in ("torque_setpoint_achieved", "thrust_setpoint_achieved"))
                or any(r.get("actuator_saturation", [])[:4]),
            )
        if k != V or r.get("_bad"):
            continue

        def recent(topic, d=0.25):
            v = state.get(topic, {})
            return v if not v.get("_bad") and 0 <= t - v.get("timestamp", 0) * 1e-6 <= d else {}

        armed = recent(S, 0.75).get("arming_state")
        land = recent("vehicle_land_detected", 0.75).get("landed")
        q = recent(Q).get("q")
        w = recent(W).get("xyz")
        thrust = recent(F).get("xyz")
        hor = np.hypot(r["vx"], r["vy"])
        vz = r["vz"]
        flying = land == 0 and armed == 2
        mark("上锁静止", armed == 1 and np.hypot(hor, vz) < P["static_m_s"])
        mark("地面动力", land == 1 and armed == 2 and thrust and thrust[2] < 0)
        mark("水平平移", flying and hor >= threshold("水平平移", "horizontal_m_s"))
        mark("垂向运动", flying and abs(vz) >= threshold("垂向运动", "vertical_m_s"))
        if land == 1:
            last_ground = t
        if flying:
            last_air = t
        mark("起飞过渡", flying and vz < -0.2 and last_ground is not None and 0 <= t - last_ground < 3)
        mark(
            "降落过渡",
            armed == 2 and vz > 0.2 and recent("vehicle_land_detected", 0.75).get("ground_contact") == 1,
        )
        mark("降落结束", land == 1 and last_air is not None and 0 <= t - last_air < 3)
        mark(
            "水平悬停",
            flying
            and q
            and 1 - 2 * (q[1] ** 2 + q[2] ** 2) > P["cos_tilt"]
            and hor < 0.3
            and abs(vz) < 0.2,
        )
        mark("姿态激励", w and np.hypot(*w[:2]) >= threshold("姿态激励", "rate_rad_s"))
        mark("偏航激励", w and abs(w[2]) >= threshold("偏航激励", "rate_rad_s"))
    for key in list(runs):
        finish(key)
    for x in a.tables["gaps"]:
        if x["end_us"] - x["start_us"] >= 300000:
            a.windows.append(("断流 " + x["topic"], x["start_us"] / 1e6, x["end_us"] / 1e6, "源戳间隔"))
    for x in a.tables["recovery"]:
        v = x["first_visible_integral"]
        if v:
            start = v - x["delay_us"]
            if start < v:
                a.windows.append(("恢复 " + x["channel"], start / 1e6, v / 1e6, "可见故障至再积分"))


def signals(a, t, ch, y):
    # Backward as-of join within the same source domain, never across invalid content.
    keys = [
        (F, "xyz", 0.15),
        (T, "xyz", 0.15),
        (W, "xyz", 0.15),
        (Q, "q", 0.15),
        ("battery_status", "voltage_v", 0.5),
        ("battery_status", "current_a", 0.5),
        (A, "torque_setpoint_achieved", 0.25),
        (A, "thrust_setpoint_achieved", 0.25),
    ]
    out = {}
    for k, f, age in keys:
        rr = [r for r in a.streams[k] if f in r]
        if not rr:
            continue
        st = np.array([r.get("timestamp_sample", r["timestamp"]) for r in rr]) * 1e-6
        if np.any(np.diff(st) <= 0):
            continue
        idx = np.searchsorted(st, t, side="right") - 1
        values = np.array([r[f] for r in rr], float).reshape(len(st), -1)
        valid = (idx >= 0) & (t - st[idx] <= age) & np.isfinite(values[idx]).all(1)
        for j, x in enumerate(values[idx].T):
            out[f"{k}.{f}.{j}"] = dict(n=int(valid.sum()), r=[corr(x[valid], q[valid]) for q in y.T])
            if f == "voltage_v" and ch == "position":
                a.plot("voltage", x[valid], y[valid, 2], ["D"], "NED m/s²", "电压 V", scatter=True)
    return out


def analyze(a, manual):
    if manual:
        a.file(manual)
        rows = list(csv_rows(manual))
        for j, r in enumerate(rows):
            if "sim_us" in r:
                check(a.kind == "T10", "sim_us 仅 T10")
                if j + 1 == len(rows):
                    break
                lo, hi = int(r["sim_us"]), int(rows[j + 1]["sim_us"])
            else:
                check(r["domain"] == a.domain, "阶段时钟域不符")
                lo, hi = int(r["start_us"]), int(r["end_us"])
            check(lo < hi, "空阶段")
            a.windows.append((r["phase"], lo / 1e6, hi / 1e6, "人工记录"))
    auto(a)
    time = [
        (r["timestamp"] - (100000000 if a.kind == "D3" else 0)) / 1e6
        for r in a.rows
        if not r.get("warmup")
    ]
    sample_times = np.array(sorted(time))
    time.extend(r["sample_us"] / 1e6 for r in a.visible)
    if time:
        a.windows.insert(0, ("全记录", min(time), max(time) + 1e-6, "全记录"))
    valid = []
    for name, lo, hi, why in a.windows:
        counts = []
        result = {}
        duration = hi - lo
        for c, ch in enumerate(CHANNELS):
            rows = [
                r
                for r in a.visible
                if r["channel"] == ch
                and lo <= r["sample_us"] / 1e6 < hi
                and all(r[k] is not None for k in ("innovation", "disturbance"))
            ]
            t = np.array([r["sample_us"] * 1e-6 for r in rows])
            counts.append(len(t))
            if not len(t):
                continue
            d = np.diff(t)
            nominal = np.median(d[d > 0]) if np.any(d > 0) else 0
            if a.kind == "D3":
                nominal = 0.02 if ch == "position" else 0.01
            gaps = np.maximum(0, np.diff(np.r_[lo, t, hi]) - nominal)
            stat = dict(
                n=len(t),
                distinct_hz=len(t) / duration,
                longest_gap_s=max(gaps),
                invalid_fraction=min(1, gaps.sum() / duration) if nominal else None,
                method="按名义周期估计可见空缺，不推断节点丢帧",
            )
            for field in ("innovation", "disturbance"):
                data = np.array([r[field] for r in rows])
                stat[field] = stats(t, data, name in ("水平悬停", "hover", "稳态", "settled"))
                if name == "全记录":
                    spec = spectrum(t, data)
                    stat[field]["spectrum"] = spec
                    if field == "disturbance":
                        if a.kind != "D3":
                            stat["correlation"] = signals(a, t, ch, data)
                        if "hz" in spec:
                            a.plot(
                                "psd" + str(c),
                                spec["hz"],
                                spec["psd"],
                                list("xyz"),
                                "(SI)²/Hz",
                                "频率 Hz",
                                str(spec["segment"]),
                            )
                    a.plot(
                        field + str(c),
                        t,
                        data,
                        list("NED" if not c else "FRD"),
                        ("NED m/s" if not c else "FRD rad/s") + ("²" if field == "disturbance" else ""),
                    )
            result[ch] = stat
        good = duration >= P["window_s"] and min(counts) >= P["min_integrations_per_channel"]
        valid.append(good)
        a.metrics[f"{len(valid)} {name}"] = result or {"reason": "无可见有效积分向量"}
        a.tables["phases"].append(
            dict(
                phase=name,
                start_s=lo,
                stop_s=hi,
                duration_s=duration,
                records=int(np.diff(np.searchsorted(sample_times, [lo, hi]))[0]),
                position_n=counts[0],
                attitude_n=counts[1],
                invalid_fraction=[result.get(ch, {}).get("invalid_fraction") for ch in CHANNELS],
                basis=why,
                confidence="候选" if why in ("自动候选", "源戳间隔") else "记录",
                excluded="" if good else "时长或不同积分不足，仅描述",
            )
        )
    if a.kind not in ("D3", "D2"):
        a.summary["可见有效积分率"] = {
            ch: (
                sum(x["channel"] == ch for x in a.visible) / len(a.status)
                if a.status and any("position_eso_status" in r for r in a.status)
                else None
            )
            for ch in CHANNELS
        }
        if a.l3:
            a.summary["逐拍有效积分率"] = {
                ch: sum(x["channel"] == ch and not x["init"] for x in a.tables["observer_replay"])
                / len(a.streams[k])
                for ch, k in zip(CHANNELS, (V, W))
            }
    if a.kind != "D3":
        a.test(
            "H1",
            "独立外扰精度",
            "同步外扰真值",
            "实机未冻结",
            None,
            0,
            NA if a.mode0 or a.kind == "D2" else IE,
            "无观测或固定输入研究" if a.mode0 or a.kind == "D2" else "没有可靠真值，不计算真实外扰 RMSE",
            "metrics.json",
        )
    a.test(
        "I1",
        "动力模型适用性",
        "同构型标定和独立动力测量",
        "待实测",
        None,
        0,
        IE,
        "无完整实测链，相关不证明因果",
        "metrics.json",
    )
