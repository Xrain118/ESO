"""Pair selection never consults estimates. Visible endpoint and causal paths are separate."""

from collections import deque, Counter
from tools.calibration import logs, replay
from .contract import (
    CHANNELS,
    D0,
    F,
    FAIL,
    HARD,
    IE,
    NA,
    PASS,
    PRIMARY,
    Path,
    Q,
    ROOT,
    T,
    V,
    VECTORS,
    W,
    WARN,
    aggregate,
    check,
    csv_rows,
    defaultdict,
    np,
    profile,
)
from .time_audit import select, source


def close(x, y, kind="double"):
    return bool(np.allclose(x, y, atol=HARD[kind + "_abs"], rtol=HARD[kind + "_rel"]))


def quant(x):
    return np.array(x, dtype=np.float32).astype(float)


def vector(r):
    if r["topic"] == V:
        return quant([r["v" + i] for i in "xyz"])
    return quant(r["q" if r["topic"] == Q else "xyz"])


def references(h, ch, rows):
    old = None
    values = []
    for row in rows:
        t, init = row[:2]
        if init:
            old = None
        y, q, u = row[2:5], row[5:9], row[9:12]
        known = profile.position(h, q, u) if ch == "position" else profile.attitude(h, y, u)
        state, inn, dist = logs.step(h, ch, old, int(t), y, known)
        old = (int(t), state, y, known, None)
        values.append([*known, *inn, *dist, *state])
    out = np.array(values)
    check(np.isfinite(out).all(), "Python 非有限")
    return out


def calculate(engine, h, ch, rows):
    rows = np.array(rows, float)
    refs = references(h, ch, rows)
    blocks = np.split(rows, np.where(np.diff(rows[:, 0]) <= 0)[0] + 1)
    cpp = np.vstack([engine(h, ch, b) for b in blocks])
    # D0 bridge exposes innovation = y - h. Both are binary64 here.
    cpp = np.c_[cpp, rows[:, 2:5] - cpp[:, 3:6]]
    return refs, cpp


def build(a):
    engine = replay.Engine(a.out, D0)
    for f in engine.sources:
        a.file(Path(f))
    return engine


def causal(a):
    h = a.h
    group = defaultdict(list)
    histories = {k: deque(maxlen=64) for k in (F, T, Q)}
    prev = {}
    high = {}
    counters = {}

    def reset(i, reason):
        prev.clear()
        for d in histories.values():
            d.clear()
        a.tables["resets"].append(dict(row=i, reason=reason))

    for r in a.rows:
        k = r["topic"]
        if k not in PRIMARY:
            continue
        t = source(r)
        pos = k == V
        i = r["_row"]
        if a.full:
            if "_pair" not in r:
                continue
            pair, last, dt = r["_pair"]
        else:
            now = r["timestamp"]
            cap = h["input_timeout_us"]
            if not t or not 0 < t <= now or now - t > cap or t < high.get(k, 0) or r["_bad"]:
                reset(i, "时间、字段或载荷异常")
                continue
            if high.get(k) == t:
                continue
            high[k] = t
            counts = tuple(
                r[x]
                for x in (
                    "xy_reset_counter",
                    "z_reset_counter",
                    "vxy_reset_counter",
                    "vz_reset_counter",
                    "quat_reset_counter",
                )
                if x in r
            )
            if counts != counters.get(k, counts):
                reset(i, "EKF")
            counters[k] = counts
            if any(now - min(map(source, p)) > cap for p in prev.values()):
                reset(i, "保持到期")
            if k in histories:
                histories[k].append(r)
                continue
            pair = [
                select(histories[key], t, h["match_tolerance_us"]) for key in ((F, Q) if pos else (T,))
            ]
            if not all(pair) or any(now - source(p) > cap for p in pair):
                reset(i, "缺少因果配对或超龄")
                continue
            last = prev.get(k)
            dt = t - source(last[0]) if last else 0
            if last and not h["min_dt_us"] <= dt <= h["max_dt_us"]:
                reset(i, "dt")
                continue
            prev[k] = [r, *pair]
        values = [
            t,
            int(not last),
            *vector(r),
            *(vector(pair[1]) if pos else [1, 0, 0, 0]),
            *vector(pair[0]),
        ]
        group["position" if pos else "attitude"].append((r, pair, last, dt, values))
    return group


def check_trace(r, result, prev, pair, last, delta):
    fields = (
        "used_us",
        "held_us",
        "dt_s",
        "integrated",
        "known",
        "h_before",
        "h_after",
        "innovation",
        "disturbance",
        "budget_us",
        "held_known",
        "update_count",
    )
    if any(k not in r for k in fields):
        return IE
    values = [r, *pair]
    budget = [
        min(x["_expiry"][0] - r["wall_us"], x["_expiry"][1] - r["steady_us"])
        for x in values + (last or [])
    ]
    if (
        r["used_us"] != [source(p) for p in pair]
        or r["held_us"] != ([source(p) for p in last] if last else [])
        or abs(r["dt_s"] - delta / 1e6) > 1e-12
        or r["integrated"] != bool(delta)
        or r["budget_us"] != budget
    ):
        return FAIL
    targets = dict(known=result[:3], h_after=result[9:], innovation=result[3:6], disturbance=result[6:9])
    if last:
        targets.update(h_before=prev[9:], held_known=prev[:3])
    elif r["h_before"] or r["held_known"]:
        return FAIL
    return PASS if all(np.shape(r[k]) == (3,) and close(r[k], v) for k, v in targets.items()) else FAIL


def compare(a):
    if not a.h or a.h.get("identity") == "unverified":
        return
    groups = causal(a)
    if not groups:
        return
    engine = build(a)
    idx = defaultdict(list)
    for r in a.rows:
        if r["topic"] in PRIMARY:
            idx[r["topic"], source(r)].append(r)
    matched = defaultdict(list)
    errors = []
    integrated = proven = 0
    checks = []
    for ch, group in groups.items():
        py, cpp = calculate(engine, a.h, ch, [b[-1] for b in group])
        errors.append(float(np.max(abs(py - cpp))))
        a.info["math_bad"] = a.info.get("math_bad", False) or not close(py, cpp)
        for j, (r, pair, last, dt, values) in enumerate(group):
            t = source(r)
            proof = check_trace(r, cpp[j], cpp[j - 1], pair, last, dt) if a.trace_ok else IE
            if a.trace_ok and r.get("update_count") != r.get("_update_count"):
                proof = FAIL
            checks.append(proof)
            integrated += bool(dt)
            proven += bool(dt and proof == PASS)
            x = dict(
                channel=ch,
                row=r["_row"],
                sample_us=t,
                input_us=source(pair[0]),
                q_us=source(pair[1]) if len(pair) > 1 else None,
                dt_s=dt / 1e6,
                init=not bool(dt),
                known=cpp[j, :3],
                innovation=cpp[j, 3:6],
                disturbance=cpp[j, 6:9],
                h=cpp[j, 9:],
                held_us=[source(p) for p in last] if last else [],
                python_max_abs=np.max(abs(cpp[j] - py[j])),
                proof=proof,
            )
            a.tables["observer_replay"].append(x)
            matched[ch, t].append(x)
    unmatched = diff = explained = n = 0
    for z in a.tables["pairing_audit"]:
        if not z["integrated"]:
            continue
        ch, t = z["channel"], z["sample_us"]
        pos = ch == "position"
        m = matched.get((ch, t), [])
        keys = [(V if pos else W, t), (F if pos else T, z["input_us"])]
        if pos:
            keys.append((Q, z["q_us"]))
        out = dict(row=z["row"], channel=ch, t=t, reported=z["input_us"], q=z["q_us"])
        if len(m) != 1 or any(len(idx[k]) != 1 or idx[k][0]["_bad"] for k in keys):
            unmatched += 1
            out["reason"] = "配对历史缺失或不唯一" if len(m) != 1 else "原始样本缺失或不唯一"
            a.tables["unmatched"].append(out)
            continue
        n += 1
        meas, cmd, *rot = [idx[k][0] for k in keys]
        x = m[0]
        known = (
            profile.position(a.h, vector(rot[0]), vector(cmd))
            if pos
            else profile.attitude(a.h, vector(meas), vector(cmd))
        )
        same = (x["input_us"], x["q_us"]) == (z["input_us"], z["q_us"])
        out.update(
            causal=x["input_us"],
            known_reported=known,
            known_delta=known - x["known"],
            same=same,
            input_before_measurement=cmd["_row"] < meas["_row"],
        )
        if not same:
            diff += 1
            order = not pos and max(x["input_us"], z["input_us"]) == t and len(idx[T, t]) == 1
            if order:
                now = idx[T, t][0]
                older = min(x["input_us"], z["input_us"])
                order = bool(
                    older < t
                    and t - older <= a.h["match_tolerance_us"]
                    and (now["_row"] < meas["_row"]) == (x["input_us"] == t)
                    and idx[T, older][0]["_row"] < meas["_row"]
                )
            explained += order
            out["cause"] = "同拍回调顺序可解释" if order else "配对不同"
        elif all(z[k] != None for k in ("h", "innovation", "disturbance")):
            out["cause"] = (
                "float32 容差内"
                if all(close(z[k], x[k], "float") for k in ("h", "innovation", "disturbance"))
                else "历史或重置路径待核"
            )
            out["conditional_max_abs"] = max(
                float(np.max(abs(x[k] - z[k]))) for k in ("h", "innovation", "disturbance")
            )
        a.tables["visible_compare"].append(out)
    a.summary["replay_init"] = dict(
        Counter(v["channel"] for v in a.tables["observer_replay"] if v["init"])
    )
    a.summary.update(
        visible_classification=dict(Counter(v.get("cause", "未核") for v in a.tables["visible_compare"]))
    )
    a.summary.update(
        compared=n,
        unmatched=unmatched,
        pair_differences=diff,
        order_possible=explained,
        replay_updates=integrated,
        proven_integrations=proven,
        cpp_python_max_abs=max(errors),
    )
    a.info["l3_bad"] = FAIL in checks
    if a.trace_ok:
        by_row = {x["row"]: x for x in a.tables["observer_replay"]}
        wrong = []
        for r in a.status:
            for k, ch in zip((V, W), CHANNELS):
                x = by_row.get(r["_ends"].get(k))
                pre = ch + "_eso_"
                if x is None:
                    if r[pre + "timestamp_sample"] or r[pre + "status"] != 7:
                        wrong.append(r["_row"])
                    continue
                name = pre + ("thrust" if k == V else "torque") + "_timestamp_sample"
                if (
                    r[pre + "timestamp_sample"] != x["sample_us"]
                    or r[name] != x["input_us"]
                    or (k == V and r[pre + "attitude_timestamp_sample"] != x["q_us"])
                    or r[pre + "status"] != int(not x["init"])
                    or abs(r[pre + "dt_s"] - x["dt_s"]) > 1e-12
                    or any(
                        not close(r[pre + f], x[key], "float")
                        for f, key in zip(VECTORS[ch], ("h", "innovation", "disturbance"))
                    )
                ):
                    wrong.append(r["_row"])
        a.summary["status_trace_mismatch"] = wrong[:50]
        a.info["l3_bad"] |= bool(wrong)
        for event in a.tables["callbacks"]:
            if not event["clear"]:
                continue
            for ch in CHANNELS:
                later = [
                    r
                    for r in a.tables["observer_replay"]
                    if r["row"] > event["row"] and r["channel"] == ch
                ]
                first = next((r for r in later if not r["init"]), None)
                a.tables["recovery"].append(
                    dict(
                        channel=ch,
                        callback=event["row"],
                        history_clear=True,
                        first_init_us=later[0]["sample_us"] if later and later[0]["init"] else None,
                        first_integral_us=first["sample_us"] if first else None,
                        first_visible_integral=None,
                        stale=any(
                            r["sample_us"] < event["wall_us"] or r["input_us"] < event["wall_us"]
                            for r in later[:1]
                        ),
                        retrust_us=next(
                            (
                                v["steady_us"]
                                for v in a.tables["callbacks"]
                                if v["trusted"] and v["row"] >= event["row"]
                            ),
                            None,
                        ),
                    )
                )
    a.l3 = bool(
        a.trace_ok
        and not a.info["l3_bad"]
        and aggregate(checks) == PASS
        and all(len(groups.get(k, [])) > 1 for k in CHANNELS)
        and a.summary.get("last_count") == integrated
        and proven == integrated
        and not a.summary["guard_mismatch"]
        and not diff
        and not unmatched
        and not a.tables["nonfinite"]
        and a.summary["complete_streams"] == 10
        and not a.info.get("math_bad")
    )
    if a.trace_ok:
        clear = [v for v in a.tables["recovery"] if "callback" in v]
        if clear:
            a.test(
                "G2",
                "清空与恢复路径",
                "L3 复位、保持、重建",
                "首拍初始化、无跨段使用",
                len(clear),
                len(clear),
                (
                    FAIL
                    if a.info["l3_bad"] or any(v["stale"] for v in clear)
                    else (
                        PASS
                        if a.l3 and all(v["first_init_us"] and v["first_integral_us"] for v in clear)
                        else IE
                    )
                ),
                "每通道每次清空独立计",
                "recovery.csv",
            )
    if a.kind == "ULog" and a.identity == "historical_sitl":
        old = ROOT / "output/m9-d1/delivery/ulog/pairs.csv"
        a.file(old)
        archived = {(v["channel"], int(v["sample_us"])): int(v["input_us"]) for v in csv_rows(old)}
        now = {(x["channel"], x["sample_us"]): x["input_us"] for x in a.tables["observer_replay"]}
        a.summary.update(
            d1_pairs=len(archived),
            d4_pairs=len(now),
            only_d1=len(archived.keys() - now.keys()),
            only_d4=len(now.keys() - archived.keys()),
            different_command=sum(archived[k] != now[k] for k in archived.keys() & now.keys()),
        )
        a.tables["ulog_delta"] = [
            dict(channel=k[0], sample_us=k[1], d1=archived.get(k), d4=now.get(k))
            for k in sorted(archived.keys() | now.keys())
            if archived.get(k) != now.get(k)
        ]
    if a.kind == "T10":
        mismatches = Counter(v["channel"] for v in a.tables["visible_compare"] if not v["same"])
        a.summary.update(position_diff=mismatches["position"], attitude_diff=mismatches["attitude"])
        if hasattr(a, "trace"):
            for k in (
                "pairs.csv",
                "mismatches.csv",
                "status_delta.csv",
                "status_unmatched.csv",
                "trace.json",
            ):
                a.file(a.trace / k)
            archived = {
                (r["channel"], int(r["sample_us"])): (int(r["input_us"]), int(r["q_us"]), int(r["init"]))
                for r in csv_rows(a.trace / "pairs.csv")
            }
            a.summary["trace_exact"] = len(archived) == len(matched) and all(
                archived.get(k) == (x[0]["input_us"], x[0]["q_us"] or 0, x[0]["init"])
                for k, x in matched.items()
            )


def replay_checks(a):
    if not a.mode0:
        compare(a)
    n = len(a.tables["observer_replay"])
    delta = a.summary["update_delta"]
    a.summary.setdefault("proven_integrations", 0)
    a.summary["unverified_integrations"] = (
        max(0, delta - a.summary["proven_integrations"]) if delta != None else None
    )
    a.summary["evidence"] = (
        "L3"
        if a.l3
        else (
            "L2"
            if a.status and all(any(not r["_bad"] for r in a.streams[k]) for k in PRIMARY)
            else "L1" if a.status else "raw_only"
        )
    )
    a.test(
        "F1",
        "同输入公式交叉",
        "D0 C++ + 独立 Python",
        "double 合同",
        a.summary.get("cpp_python_max_abs"),
        n,
        (
            FAIL
            if a.info.get("math_bad")
            else NA if a.mode0 else PASS if n and not a.tables["nonfinite"] else WARN if n else IE
        ),
        "Mode 0 无观测器" if a.mode0 else "相同输入下核算，未证明历史路径",
        "observer_replay.csv",
        "SI",
    )
    a.test(
        "F2",
        "内部逐拍一致性",
        "L3",
        "完整逐拍且计数闭合",
        a.summary["proven_integrations"],
        n,
        FAIL if a.info.get("l3_bad") else NA if a.mode0 else PASS if a.l3 else IE,
        (
            "Mode 0 不适用"
            if a.mode0
            else "核验实际配对、保持、状态和计数" if a.l3 else "缺唯一完整内部路径"
        ),
        "observer_replay.csv",
    )
