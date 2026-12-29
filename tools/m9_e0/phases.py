"""Retrospective candidates. Nothing here can start, stop or steer a recording."""

from itertools import groupby
import numpy as np
from .data import U, L, V, W, F, Q


def runs(values, times):
    start = 0
    for val, group in groupby(values):
        end = start + sum(1 for _ in group)
        yield val, start, end, float(times[start]), float(
            times[end] if end < len(times) else times[-1]
        )
        start = end


def euler(q):
    q = q.astype(float)
    norm = np.linalg.norm(q, axis=1)
    q[np.abs(norm - 1) > 0.01] = np.nan
    w, x, y, z = (q / norm[:, None]).T
    return np.rad2deg(
        np.column_stack(
            (
                np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)),
                np.arcsin(np.clip(2 * (w * y - z * x), -1, 1)),
                np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)),
            )
        )
    )


def position_ok(pos):
    return np.logical_and.reduce(
        [pos[k].astype(bool) for k in ("xy_valid", "z_valid", "v_xy_valid", "v_z_valid")]
        + [np.isfinite(pos[k]) for k in ("x", "y", "z", "vx", "vy", "vz")]
    )


def classify(streams, duration):
    # A bounded regular display grid also emits UNKNOWN during complete outages.
    if U not in streams or duration <= 0 or duration > 86400:
        return [], []
    t = np.arange(0, duration, 0.1)

    def recent(name, age, key):
        if name not in streams or key not in streams[name]:
            return np.full(len(t), np.nan)
        d = streams[name]
        i = np.searchsorted(d["t"], t, "right") - 1
        return np.where((i >= 0) & (t - d["t"][i] <= age), d[key][i], np.nan)

    status = recent(U, 0.75, "arming_state")
    landed = recent(L, 0.6, "landed")
    contact = recent(L, 0.6, "ground_contact")
    phases = np.full(len(t), "未知", object)
    armed = status == 2
    seen = np.maximum.accumulate(armed)
    phases[(status == 1) & (landed == 1) & ~seen] = "地面"
    phases[(status == 1) & (landed == 1) & seen] = "上锁"
    phases[(status == 1) & (landed == 0)] = "上锁与着陆状态冲突"
    phases[armed & (landed == 1)] = "解锁"
    airborne = armed & (landed == 0) & (contact == 0)
    phases[airborne] = "空中"
    if (
        V in streams
        and {"x", "y", "z", "vx", "vy", "vz", "xy_valid", "z_valid", "v_xy_valid", "v_z_valid"}
        <= streams[V].keys()
    ):
        p = streams[V]
        p["valid"] = position_ok(p)
        valid = airborne & (recent(V, 0.2, "valid") == 1)
        speed = np.hypot(recent(V, 0.2, "vx"), recent(V, 0.2, "vy"))
        vz = recent(V, 0.2, "vz")
        phases[valid] = "运动"
        phases[valid & (vz < -0.25)] = "起飞或爬升"
        phases[valid & (vz > 0.25)] = "下降或降落"
        if W in streams and F in streams and Q in streams:
            streams[W]["rate"] = np.linalg.norm(streams[W]["xyz"], axis=1)
            streams[Q]["tilt"] = np.max(abs(euler(streams[Q]["q"])[:, :2]), axis=1)
            streams[F]["up"] = -streams[F]["xyz"][:, 2]
            up = recent(F, 0.2, "up")
            phases[
                valid
                & (speed < 0.25)
                & (abs(vz) < 0.2)
                & (recent(W, 0.2, "rate") < 0.35)
                & (recent(Q, 0.2, "tilt") < 15)
                & (up > 0.05)
                & (up <= 1)
            ] = "悬停"
        for name, i, j, a, b in runs(phases.copy(), t):
            if name == "悬停" and b - a < 1:
                phases[i:j] = "运动"
    spans = []
    hover = []
    for name, _, j, a, b in runs(phases, t):
        if j == len(t):
            b = duration
        spans.append(dict(phase=name, start_s=a, end_s=b))
        if name != "悬停":
            continue
        p = streams[V]
        ix = (p["t"] >= a) & (p["t"] < b)
        counters = ("xy_reset_counter", "z_reset_counter", "vxy_reset_counter", "vz_reset_counter")
        if (
            ix.sum() < 2
            or not p["valid"][ix].all()
            or np.max(np.diff(p["t"][ix])) > 0.2
            or any(np.any(np.diff(p[k][ix])) for k in counters if k in p)
        ):
            spans[-1]["phase"] = "悬停待复核"
            continue
        x, y, z = [p[k][ix] for k in "xyz"]
        d = streams[F]
        thrust = -d["xyz"][(d["t"] >= a) & (d["t"] < b), 2]
        thrust = thrust[(thrust > 0) & (thrust <= 1)]
        row = dict(
            start_s=a,
            end_s=b,
            drift_m=float(np.hypot(x[-1] - x[0], y[-1] - y[0])),
            max_radius_m=float(np.hypot(x - x[0], y - y[0]).max()),
            altitude_std_m=float(z.std()),
            altitude_range_m=float(np.ptp(z)),
        )
        if len(thrust):
            row.update(
                up_command_p50=float(np.median(thrust)),
                up_command_p95=float(np.percentile(thrust, 95)),
                nominal_headroom=float(1 - np.percentile(thrust, 95)),
            )
        hover.append(row)
    return spans, hover
