"""Pair only unique DDS exchanges. No nearest-neighbour wall/boot joins."""

from collections import Counter

import numpy as np

from tools.calibration.logs import sync_ok

REQUIRED = {
    "timestamp",
    "remote_timestamp",
    "source_protocol",
    "estimated_offset",
    "observed_offset",
    "round_trip_time",
}


def fit(segment):
    # Center integer clocks before converting elapsed times to float.
    x, y, z = np.asarray(segment, dtype=np.int64).T
    dt = (x - x[0]).astype(float)

    def line(v):
        rel = (v - v[0]).astype(float)
        k, b = np.polyfit(dt, rel, 1)
        error = rel - (k * dt + b)
        return dict(
            origin_us=int(v[0]),
            intercept_us=b,
            slope=k,
            drift_ppm=(k - 1) * 1e6,
            max_error_us=float(max(abs(error))),
            p95_error_us=np.percentile(abs(error), 95),
            residual_interval_95_us=np.percentile(error, [2.5, 97.5]).tolist(),
        )

    agent, mono = line(y), line(z)
    ok = all(abs(m["drift_ppm"]) <= 1000 and m["max_error_us"] <= 5000 for m in (agent, mono))
    return dict(
        count=len(segment), boot_us=[int(x[0]), int(x[-1])], agent=agent, mono=mono, accepted=ok
    )


def align(ros, ulog):
    result = dict(status="分域", segments=[], matched=0, rejected=0, anchors=[])
    if (
        not REQUIRED <= ros.keys()
        or not REQUIRED <= ulog.keys()
        or not {"wall_ns", "mono_ns"} <= ros.keys()
    ):
        result["reason"] = "缺同一 DDS 交换的双方记录或接收双钟"
        return result
    ids = Counter(int(i) for i in ulog["remote_timestamp"])
    unique = {int(i): j for j, i in enumerate(ulog["remote_timestamp"]) if ids[int(i)] == 1 and i}
    once = Counter(int(i) for i in ros["remote_timestamp"])
    current = []

    def flush():
        if len(current) >= 4 and current[-1][0] - current[0][0] >= 3_000_000:
            result["segments"].append(fit(current))
        current.clear()

    for i, r in enumerate(ros["remote_timestamp"]):
        j = unique.get(int(r))
        record = {k: int(ros[k][i]) for k in REQUIRED}
        pub = record["timestamp"]
        now = int(ros["wall_ns"][i]) // 1000
        bt = int(ros["mono_ns"][i]) // 1000
        if (
            j is None
            or once[int(r)] != 1
            or not sync_ok(record, pub, now, None)
            or any(record[k] != int(ulog[k][j]) for k in REQUIRED - {"timestamp"})
        ):
            result["rejected"] += 1
            flush()
            continue
        boot = int(ulog["timestamp"][j])
        if boot <= 0 or abs(boot - record["estimated_offset"] - pub) > 5000:
            result["rejected"] += 1
            flush()
            continue
        point = (boot, pub, bt - (now - pub))
        if current:
            steps = [v - a for v, a in zip(point, current[-1])]
            if min(steps) < 100000 or max(steps) > 2500000 or max(steps) - min(steps) > 5000:
                flush()
        current.append(point)
        result["matched"] += 1
        result["anchors"].append(
            dict(remote_us=int(r), boot_us=boot, agent_us=pub, rx_mono_us=bt, rx_wall_us=now)
        )
    flush()
    valid = [s for s in result["segments"] if s["accepted"]]
    if valid:
        result["status"] = "分段对齐"
    else:
        result["reason"] = "没有连续至少四个合格锚点且覆盖三秒的稳定片段"
    return result


def project(boot, alignment, origin_ns):
    """Only interpolate unique covered segments, leaving ambiguous restart overlaps empty."""
    merged = np.full(len(boot), np.nan)
    if np.any(np.diff(boot) < 0):
        return merged
    hits = np.zeros(len(boot), int)
    for s in alignment["segments"]:
        if s["accepted"]:
            a, b = s["boot_us"]
            m = s["mono"]
            mask = (boot >= a) & (boot <= b)
            merged[mask] = (
                (m["origin_us"] * 1000 - origin_ns) / 1000
                + m["intercept_us"]
                + m["slope"] * (boot[mask] - a)
            ) / 1e6
            hits[mask] += 1
    merged[hits != 1] = np.nan
    return merged
