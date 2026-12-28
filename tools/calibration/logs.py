"""Independent source-sample replay, not an emulation of the ROS safety gate."""

from collections import Counter, defaultdict, deque

import numpy as np

from .common import G, arr, check, plot, save, table, write
from .profile import attitude, position, rotation
from .streams import PRIMARY, A, B, F, H, M, Q, S, T, V, W


def step(h, channel, old, t, y, u):
    alpha = np.array(h[channel + "_alpha"]) / h[channel + "_epsilon"]

    def correction(e):
        a = np.exp(-abs(e))
        return alpha * e / (h["w"] + h["d"] * a / (1 + a * a))

    state = y.copy()
    if old:
        prev, state, held_y, held_u, _ = old
        dt = (t - prev) * 1e-6

        def rhs(z):
            return held_u + correction(held_y - z)

        k1 = rhs(state)
        k2 = rhs(state + dt * k1 / 2)
        k3 = rhs(state + dt * k2 / 2)
        k4 = rhs(state + dt * k3)
        state = state + dt * (k1 + 2 * k2 + 2 * k3 + k4) / 6
    innovation = y - state
    return state, innovation, correction(innovation)


def corr(a, b):
    if len(a) >= 8 and np.std(a) > 1e-9 and np.std(b) > 1e-9:
        return float(np.corrcoef(a, b)[0, 1])


def longest(rows):
    if len(rows) < 2:
        return np.asarray(rows)
    t = np.array([r[0] for r in rows])
    dt = np.diff(t)
    cuts = np.flatnonzero((dt <= 0) | (dt > 2 * np.median(dt))) + 1
    return max(np.split(np.array(rows), cuts), key=len)


def spectral(out, key, rows, filter_s):
    segment = longest(rows)
    if len(segment) < 64:
        return None
    t = segment[:, 0] * 1e-6
    dt = np.median(np.diff(t))
    if dt <= 0:
        return None
    grid = np.arange(t[0], t[-1], dt)
    window = np.hanning(len(grid))
    freq = np.fft.rfftfreq(len(grid), dt)
    psd, delay = [], []
    for i in range(3):
        y = np.interp(grid, t, segment[:, i + 1])
        u = np.interp(grid, t, segment[:, i + 4])
        p = abs(np.fft.rfft((y - y.mean()) * window)) ** 2 * dt / sum(window**2)
        p[1 : len(p) if len(y) % 2 else -1] *= 2
        psd.append(p)
        dy = np.gradient(y, dt)
        vals = [corr(u[: len(u) - k], dy[k:]) for k in range(min(len(u) // 4, int(0.25 / dt) + 1))]
        best = (
            max((v, k) for k, v in enumerate(vals) if v is not None)
            if any(v is not None for v in vals)
            else None
        )
        delay.append(
            dict(
                peak_r=best[0],
                lag_s=best[1] * dt,
                minus_filter_s=best[1] * dt - filter_s if filter_s is not None else None,
            )
            if best and best[0] > 0.3
            else None
        )
    table(out / (key + "_psd.csv"), ["Hz", "x", "y", "z"], zip(freq, *psd))
    plot(out / (key + ".svg"), freq, dict(zip("xyz", psd)), key + " · PSD / Hz")
    return dict(samples=len(grid), dt_s=dt, peak_delay=delay)


def sync_ok(r, pub, now, prev):
    remote, obs, est, rtt = (
        int(r[k])
        for k in ("remote_timestamp", "observed_offset", "estimated_offset", "round_trip_time")
    )
    if not (
        r["source_protocol"] == 2
        and 0 <= now - pub <= 250000
        and 0 <= now - remote <= 250000
        and abs(pub - remote) <= 20000
        and -remote < obs < 0
        and -remote < est < 0
        and 0 <= rtt < 10000
        and abs(obs - est) <= 5000
    ):
        return None
    if prev and not (
        100000 <= now - prev[0] <= 2500000
        and pub - prev[1] >= 100000
        and remote - prev[2] >= 100000
        and abs(est - prev[3]) <= 5000
    ):
        return None
    return now, pub, remote, est


def analyze(events, h, out, window=None, filter_s=None, tau=None, require_sync=False, watermark=None):
    history = defaultdict(lambda: deque(maxlen=64))
    counts, issues = Counter(), Counter()
    old, high, resets = {}, {}, {}
    series = {V: [], W: []}
    transitions = set()
    paired, allocator, hover, volts, stats, motors = [], [], [], [], [], []
    estimated = {}
    differences = []
    excluded = []
    epoch = 0

    def lose_sync(reason):
        nonlocal epoch, sync, floor, previous_now
        sync = floor = None
        previous_now = 0
        epoch += 1
        high.clear()
        resets.clear()
        reset(reason)

    sync = floor = None
    tol, timeout = h["match_tolerance_us"], h["input_timeout_us"]
    previous_now = 0

    def reset(reason):
        issues[reason] += 1
        excluded.append([index, epoch, topic, t, pub, now, reason])
        history.clear()
        old.clear()

    def match(topic, t, limit):
        return next(((s, x) for s, x in reversed(history[topic]) if 0 <= t - s <= limit), None)

    for index, (topic, t, pub, now, r) in enumerate(events, 1):
        counts[topic] += 1
        if topic == S:
            if r.get("source_protocol") != 2:
                continue
            if (
                not {"remote_timestamp", "estimated_offset", "observed_offset", "round_trip_time"}
                <= r.keys()
            ):
                issues["对时字段缺失"] += 1
                lose_sync("对时异常")
                continue
            if not all(
                np.isfinite(r[k])
                for k in ("remote_timestamp", "estimated_offset", "observed_offset", "round_trip_time")
            ):
                lose_sync("对时异常")
                continue
            nxt = sync_ok(r, pub, now, sync)
            if not nxt:
                lose_sync("对时异常")
            elif sync:
                floor = floor or sync[2]
            sync = nxt
            continue
        if topic == H:
            if not {"active_mode", "input_valid", "fault_flags"} <= r.keys():
                issues["状态有效位缺失"] += 1
                continue
            if r["active_mode"] == 1 and r["input_valid"] and r["fault_flags"] == 0:
                if watermark and r.get("fixture_watermark") != watermark:
                    issues["水印不符"] += 1
                    continue
                for key, ch, coord in [(V, "position", "ned_m_s2"), (W, "attitude", "frd_rad_s2")]:
                    prefix = ch + "_eso_"
                    if not {
                        prefix + "timestamp_sample",
                        prefix + "status",
                        prefix + "disturbance_hat_" + coord,
                        prefix + ("thrust" if key == V else "torque") + "_timestamp_sample",
                    } <= r.keys() or (key == V and prefix + "attitude_timestamp_sample" not in r):
                        issues["ESO 状态字段缺失"] += 1
                        continue
                    if r[prefix + "status"] != 1:
                        continue
                    stamp = int(r[prefix + "timestamp_sample"])
                    act = int(r[prefix + ("thrust" if key == V else "torque") + "_timestamp_sample"])
                    rot = int(r[prefix + "attitude_timestamp_sample"]) if key == V else 0
                    dt = r.get(prefix + "dt_s")
                    if not (
                        0 < act <= stamp <= pub
                        and stamp - act <= tol
                        and (key != V or 0 < rot <= stamp and stamp - rot <= tol)
                        and dt is not None
                        and np.isfinite(dt)
                        and dt > 0
                    ):
                        issues["状态配对戳或积分周期非法"] += 1
                        continue
                    try:
                        d = arr(r[prefix + "disturbance_hat_" + coord], (3,))
                    except ValueError:
                        issues["状态扰动无效"] += 1
                        continue
                    stats.append((epoch, key, stamp, d, act, rot))
            continue
        if topic == A:
            if not {"unallocated_torque", "unallocated_thrust"} <= r.keys():
                issues["分配残差字段缺失"] += 1
                continue
            sat = r.get("actuator_saturation")
            try:
                arr(r["unallocated_torque"], (3,))
                arr(r["unallocated_thrust"], (3,))
                if sat is not None:
                    check(
                        np.ndim(sat) == 1
                        and 4 <= len(sat) <= 16
                        and np.isin(sat, [-2, -1, 0, 1, 2]).all(),
                        "饱和字段非法",
                    )
            except ValueError:
                issues["分配残差或饱和字段非法"] += 1
                continue
            allocator.append(
                [
                    pub,
                    *r["unallocated_torque"],
                    *r["unallocated_thrust"],
                    int(np.count_nonzero(sat[:4])) if sat is not None and len(sat) >= 4 else None,
                ]
            )
            continue
        if topic == M:
            if "control" not in r or np.ndim(r["control"]) != 1:
                issues["电机指令字段缺失"] += 1
                continue
            c = r["control"][:4]
            if len(c) == 4 and np.all(np.isfinite(c)):
                motors.append((pub, *c))
            continue
        if require_sync and (not floor or not sync or not 0 <= now - sync[0] <= 2500000 or t < floor):
            issues["无可信对时"] += 1
            if sync and (now - sync[0] > 2500000 or now < sync[0]):
                lose_sync("对时过期")
            continue
        if topic == B:
            if (
                np.isfinite(r.get("voltage_v", 0))
                and r.get("voltage_v", 0) > 0
                and 0 <= now - pub <= timeout
            ):
                history[B].append((pub, r["voltage_v"]))
            continue
        if topic not in PRIMARY:
            continue
        if require_sync and now < previous_now:
            lose_sync("接收时钟回退")
            continue
        previous_now = now
        if not 0 < t <= pub <= now or now - t > timeout or t < high.get(topic, 0):
            reset("时间错配或超龄")
            continue
        if t == high.get(topic):
            issues["重复"] += 1
            continue
        high[topic] = t
        counters = tuple(
            r[k]
            for k in (
                "xy_reset_counter",
                "z_reset_counter",
                "vxy_reset_counter",
                "vz_reset_counter",
                "quat_reset_counter",
            )
            if k in r
        )
        if counters != resets.get(topic, counters):
            reset("估计器复位")
        resets[topic] = counters
        if any(now - entry[-1] > timeout for entry in old.values()):
            reset("上一保持样本超龄")
        try:
            if topic == V:
                if "xy_valid" in r:
                    check(
                        r["xy_valid"] and r["z_valid"] and np.isfinite([r[k] for k in "xyz"]).all(),
                        "位置无效",
                    )
                check(r.get("v_xy_valid") == 1 and r.get("v_z_valid") == 1, "速度有效位缺失或无效")
                y = arr([r[k] for k in ("vx", "vy", "vz")], (3,))
            elif topic == Q:
                y = arr(r["q"], (4,))
                rotation(y)
            else:
                y = arr(r["xyz"], (3,))
            if topic == F:
                check(y[0] == y[1] == 0 and -1 <= y[2] <= 0, "推力越界")
            if topic == T:
                check(max(abs(y)) <= 1, "力矩越界")
        except (KeyError, ValueError) as e:
            reset(str(e))
            continue
        if topic in (F, T, Q):
            history[topic].append((t, y))
            continue
        pair = match(F if topic == V else T, t, tol)
        q = match(Q, t, tol) if topic == V else (0, None)
        if not pair or not q or now - min(pair[0], q[0] or t) > timeout:
            reset("缺少因果配对或配对超龄")
            continue
        if topic in old and not h["min_dt_us"] <= t - old[topic][0] <= h["max_dt_us"]:
            reset("积分间隔越界")
            continue
        u = position(h, q[1], pair[1]) if topic == V else attitude(h, y, pair[1])
        ch = "position" if topic == V else "attitude"
        state, innovation, dist = step(h, ch, old.get(topic), t, y, u)
        check(np.isfinite([state, innovation, dist]).all(), "ESO 非有限")
        init = topic not in old
        if init:
            transitions.add((topic, t))
        old[topic] = (t, state, y, u, min(pair[0], q[0] or t))
        series[topic].append((t, *y, *u))
        estimated[epoch, topic, t] = dist, pair[0], q[0]
        paired.append(
            [
                ch,
                t,
                pair[0],
                q[0],
                t - pair[0],
                now - t,
                now - old[topic][-1],
                int(init),
                *u,
                *innovation,
                *dist,
            ]
        )
        if topic == V:
            thrust = -pair[1][2]
            vertical = rotation(q[1])[2, 2]
            if (
                window
                and window[0] <= t < window[1]
                and vertical > 0.996
                and np.linalg.norm(y) < 0.3
                and thrust > 0
            ):
                hover.append(thrust)
            v = match(B, t, timeout)
            if v and now - v[0] <= timeout and not init:
                volts.append((t, v[1], thrust, dist[2]))
    table(
        out / "resets.csv",
        ["index", "epoch", "topic", "sample_us", "pub_us", "now_us", "reason"],
        excluded,
    )
    unmatched = []
    for segment, key, t, d, act, rot in stats:
        if (segment, key, t) in estimated:
            estimate, a, q = estimated[segment, key, t]
            differences.append([key, t, a - act, q - rot, *np.subtract(estimate, d)])
        else:
            unmatched.append([segment, key, t, act, rot])
    table(out / "status_unmatched.csv", ["epoch", "topic", "sample_us", "input_us", "q_us"], unmatched)
    table(
        out / "status_delta.csv",
        ["topic", "sample_us", "actuation_delta_us", "orientation_delta_us", "dx", "dy", "dz"],
        differences,
    )
    table(
        out / "pairs.csv",
        [
            "channel",
            "sample_us",
            "input_us",
            "q_us",
            "lag_us",
            "age_us",
            "oldest_age_us",
            "init",
            *[k + axis for k in ("known_", "innovation_", "disturbance_") for axis in "xyz"],
        ],
        paired,
    )
    table(
        out / "allocator.csv",
        ["timestamp", "rx", "ry", "rz", "fx", "fy", "fz", "saturated_count"],
        allocator,
    )
    table(out / "voltage.csv", ["timestamp", "V", "h", "disturbance_z"], volts)
    spectra = {}
    for key, rows in series.items():
        starts = [i for i, row in enumerate(rows) if (key, row[0]) in transitions] + [len(rows)]
        span = max(zip(starts, starts[1:]), key=lambda s: s[1] - s[0], default=(0, 0))
        spectra[key] = spectral(out, key, rows[span[0] : span[1]], filter_s)
    hh = float(np.median(hover)) if len(hover) >= 10 else None
    correlation = None
    if len(volts) >= 8:
        _, v, th, d = np.array(volts).T
        correlation = dict(V_h=corr(v, th), V_disturbance=corr(v, d), h_disturbance=corr(th, d))
    # Residual includes drag, unmodelled forces, mass errors, input delay and noise.
    residuals = []
    if tau is not None and len(series[V]) > 1:
        check(min(tau) > 0, "电机时间常数必须为正")
        force = None
        for prev, row in zip(series[V], series[V][1:]):
            dt = (row[0] - prev[0]) * 1e-6
            if (V, row[0]) in transitions or dt <= 0 or dt > h["max_dt_us"] * 1e-6:
                force = None
                continue
            target = np.array(prev[4:]) - np.array([0, 0, G])
            if force is None:
                force = target
            time_constant = tau[0] if np.linalg.norm(target) >= np.linalg.norm(force) else tau[-1]
            force = target + (force - target) * np.exp(-dt / time_constant)
            observed = np.subtract(row[1:4], prev[1:4]) / dt - [0, 0, G]
            residuals.append([row[0], *((observed - force) * h["mass_kg"])])
    table(out / "residual.csv", ["timestamp", "north_N", "east_N", "down_N"], residuals)
    table(out / "motors.csv", ["timestamp", "u0", "u1", "u2", "u3"], motors)
    if not paired:
        issues["无可用配对，无法复算两路 ESO"] += 1
    for key in PRIMARY:
        if not counts[key]:
            issues["缺少 " + key] += 1
    if paired:
        for ch in ("position", "attitude"):
            data = [r for r in paired if r[0] == ch]
            if len(data) > 1:
                plot(
                    out / (ch + "_disturbance.svg"),
                    (np.array([r[1] for r in data]) - data[0][1]) * 1e-6,
                    dict(zip("xyz", np.array([r[-3:] for r in data]).T)),
                    ("NED 扰动 m/s²" if ch == "position" else "FRD 扰动 rad/s²") + " / s",
                )
    result = dict(
        counts=dict(counts),
        issues=dict(issues),
        pairs=len(paired),
        status_comparisons=len(differences),
        status_unmatched=len(stats) - len(differences),
        pair_mismatches=sum(int(r[2] != 0 or r[3] != 0) for r in differences) if differences else None,
        hover_n=len(hover),
        hover_h=hh,
        thrust_n_per_unit=h["mass_kg"] * G / hh if hh else None,
        saturation_frames=sum(bool(r[-1]) for r in allocator)
        if any(r[-1] is not None for r in allocator)
        else None,
        correlation=correlation,
        spectra=spectra,
        filter_s=filter_s,
        motor_tau_s=tau,
        residual_rms_N=np.sqrt(np.mean(np.square(np.array(residuals)[:, 1:]), axis=0))
        if residuals
        else None,
    )
    report(out, result)
    return result


def report(out, r):
    save(out / "log.json", r)

    def show(k):
        return str(r[k]) if r.get(k) is not None else "不可辨识"

    write(
        out / "log.md",
        f"""# 离线日志复算

有效配对或已知输入记录 {r["pairs"]} 条。状态可对照 {show("status_comparisons")} 条，配对戳不一致 {show("pair_mismatches")} 条。另有 {show("status_unmatched")} 条有效通道状态未能对照。时序及有效性排除项 {r["issues"]}。
悬停窗口合格样本 {show("hover_n")}，正悬停指令中位数 {show("hover_h")}。前四路分配饱和帧 {show("saturation_frames")}。
电压、指令和垂向扰动相关性 {show("correlation")}。等效动力残差 RMS（N）{show("residual_rms_N")}。

PSD 为最长连续片段的测量谱，包含运动信号。响应时延用已知输入与测量微分的正相关峰估计，结果和滤波延迟假设见 log.json。缺少激励或滤波资料时不能分离各环节延迟。
动力残差采用上一拍姿态和指令、给定一阶时间常数，包含外扰与差分噪声。没有独立桨力真值时不能单独归因于电机。
仅作离线重算。缺失项、空序列与 null 均不可辨识。日志接收时刻不等同节点双时钟，未重建完整安全门。静态悬停不能辨识全部惯量或力矩分母。
""",
    )


def existing_csv(path, h, out):
    """Historical M3 SI traces and Gazebo FLU/ENU wrench audit."""
    a = np.genfromtxt(path, delimiter=",", names=True, encoding="utf-8-sig", ndmin=1)
    check(len(a) > 0, "空日志")
    names = a.dtype.names

    def columns(prefix):
        return np.column_stack([a[prefix + k] for k in "xyz"])

    check(
        all(np.isfinite(a[k]).all() for k in names if k not in ("status", "integrated")),
        "CSV 存在非有限数据",
    )
    if "state_us" in names:
        t = a["state_us"]
        check(np.all(a["step_end_us"] > t) and np.all(np.diff(t) > 0), "物理步长异常")
        q = np.column_stack([a["q" + k] for k in "wxyz"])
        torque = np.array([rotation(v).T @ u for v, u in zip(q, columns("t"))]) * [1, -1, -1]
        table(out / "external.csv", ["sample_us", "roll_Nm", "pitch_Nm", "yaw_Nm"], zip(t, *torque.T))
        result = dict(pairs=0, issues={"仅有仿真外力矩，不能替代原生指令": len(t)})
    else:
        pos = "velocity_ned_m_s_x" in names
        channel = "position" if pos else "attitude"
        y = columns("velocity_ned_m_s_" if pos else "angular_velocity_frd_rad_s_")
        u = columns("known_acceleration_ned_m_s2_" if pos else "known_angular_acceleration_frd_rad_s2_")
        old = None
        rows = []
        for t, v, k in zip(a["timestamp_us"], y, u):
            check(not old or h["min_dt_us"] <= t - old[0] <= h["max_dt_us"], "时间错配")
            state, e, d = step(h, channel, old, t, v, k)
            rows.append([t, *k, *e, *d])
            old = t, state, v, k, t
        table(
            out / "eso.csv",
            ["timestamp", *[s + i for s in ("known_", "innovation_", "disturbance_") for i in "xyz"]],
            rows,
        )
        result = dict(
            pairs=len(rows),
            issues={"已有 SI known_input，原始配对不可辨识": len(rows)},
            spectra=spectral(out, channel, np.c_[a["timestamp_us"], y, u], None),
        )
    report(out, result)
    return result
