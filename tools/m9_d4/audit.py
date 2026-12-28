"""Status-level evidence, independent of replay feasibility."""

from collections import Counter
from .contract import (
    C,
    CHANNELS,
    F,
    FAIL,
    FLAGS,
    H,
    ID,
    IE,
    NA,
    PASS,
    PRIMARY,
    Q,
    RESETS,
    SAFETY,
    T,
    TOPICS,
    V,
    VECTORS,
    W,
    WARN,
    np,
)
from .time_audit import content, audit_time, source, distribution


def decode(x, prefix):
    pairs = RESETS if prefix == "Reset" else FLAGS
    bits = [k for k, v in pairs.items() if k.startswith(prefix) and x & v]
    unknown = x & ~sum(pairs[k] for k in bits)
    return bits + ([f"unknown_{unknown}"] if unknown else [])


def prepare(a):
    for row_number, r in enumerate(a.rows, 1):
        k = r["topic"]
        r["_nf"] = [
            f
            for f, x in r.items()
            if isinstance(x, (list, float))
            and not (isinstance(x, list) and x and isinstance(x[0], dict))
            and not np.isfinite(x).all()
        ]
        if r["_nf"]:
            a.tables["nonfinite"].append(
                dict(row=row_number, topic=k, timestamp=r["timestamp"], fields=r["_nf"])
            )
        r["_bad"] = content(k, r) if k in TOPICS else ""
        if r["_nf"] and k == H:
            r["_bad"] = "nonfinite"
        if k == H:
            for ch in CHANNELS:
                for f in (*VECTORS[ch],):
                    name = ch + "_eso_" + f
                    if name in r and np.shape(r[name]) != (3,):
                        raise ValueError("状态数组长度错误 " + name)
    audit_time(a)
    complete = sum(
        1 for e in a.tables["time_audit"] if e["topic"] in TOPICS and e["n"] and not e["missing"]
    )
    a.status = a.streams[H]
    a.mode0 = bool(a.status) and all(x.get("active_mode") == 0 for x in a.status)
    nf = len(a.tables["nonfinite"])
    a.summary.update(
        source=a.identity,
        format=a.kind,
        clock=a.domain,
        issues=a.issues,
        nonfinite=nf,
        complete_streams=complete,
    )
    a.test(
        "A1",
        "原始通道完整性",
        "九路与状态、无截断",
        "10/10",
        complete,
        len(a.rows),
        (
            FAIL
            if a.issues or a.info.get("mixed")
            else IE if complete != 10 or not a.trace_ok else WARN if nf else PASS
        ),
        "、".join(a.issues)
        or ("身份冲突" if a.info.get("mixed") else "字段覆盖见时序表，截断需首尾序号"),
        "time_audit.csv",
        "路",
        complete / 10,
    )
    a.test(
        "A2",
        "来源链",
        "原件及摘要",
        "身份独立可核",
        a.identity,
        len(a.files),
        FAIL if a.info.get("mixed") else IE if a.identity == "unknown" else PASS,
        "合成与实机隔离",
        "input_inventory.json",
    )
    if nf:
        a.test(
            "A3",
            "非有限字段",
            "实际原始载荷",
            "逐条保留",
            nf,
            len(a.rows),
            WARN,
            "含可选参考及未使用槽，不能宣称全包有效",
            "nonfinite.csv",
        )
    if a.kind == "M0":
        a.summary["业务回调"] = sum(len(a.streams[k]) for k in TOPICS[:8])
        a.summary["故障34"] = sum(x["fault_flags"] == 34 for x in a.status)


def safety(r):
    bad = [k for k in SAFETY[:2] if k in r and r[k] not in (0, 1)]
    bad.extend(k for k in SAFETY[2:4] if k in r and r[k] != 0)
    for k in SAFETY[4:]:
        if k in r and (np.shape(r[k]) != (3,) or np.any(np.array(r[k]) != 0)):
            bad.append(k)
    if r.get("unsafe_flags"):
        bad.append("封板输出告警")
    return bad


def safety_checks(a):
    bad = []
    missing = 0
    identity_bad = []
    h = a.h
    n = len(a.status)
    for r in a.status:
        issues = safety(r)
        if a.identity == "hardware_mode1" and r.get("has_placeholder") == 1:
            identity_bad.append(r["_row"])
        if issues:
            bad.append(r["_row"])
        miss = sorted(set(SAFETY) - r.keys()) if a.kind != "M0" else []
        missing += bool(miss)
        a.tables["safety_audit"].append(
            dict(
                row=r["_row"],
                timestamp=r["timestamp"],
                requested=r.get("requested_mode"),
                active=r.get("active_mode"),
                violations=issues,
                missing=miss,
                flags=r.get("fault_flags"),
            )
        )
        if a.kind == "T10":
            if r.get("fixture_watermark") != a.mark:
                identity_bad.append(r["_row"])
        elif h.get("identity"):
            identity = h["identity"]
            digest = h["parameter_set_sha256"]
            expect = (
                identity,
                digest,
                f"{identity}:{h['version']}:{digest[:12]}",
                identity != "measured_frd",
            )
            if any(k in r and r[k] != v for k, v in zip(ID, expect)) or (
                r.get("active_mode") == 1 and identity == "unverified"
            ):
                identity_bad.append(r["_row"])
        if a.identity == "hardware_mode1" and r.get("fixture_id") not in (None, "measured_frd"):
            identity_bad.append(r["_row"])
    for r in a.rows:
        if r["topic"] == "mode" and r.get("mode") not in (0, 1):
            bad.append(r["_row"])
            a.tables["safety_audit"].append(
                dict(row=r["_row"], timestamp=r["timestamp"], violations=["mode"])
            )
    if a.kind == "T10":
        a.test(
            "D2",
            "T10 旧版参数水印",
            "SITL 原配置",
            "全部相同",
            len(identity_bad),
            n,
            FAIL if identity_bad else PASS if n else IE,
            "只核旧水印，不作 P1 身份",
            "input_inventory.json",
        )
    if a.kind == "D0":
        sent = {k: {source(v) for v in a.streams[k]} for k in PRIMARY}
        missing_injections = []
        if all(sent.values()):
            for r in a.status:
                for k, field in [
                    (V, "position_eso"),
                    (Q, "position_eso_attitude"),
                    (F, "position_eso_thrust"),
                    (W, "attitude_eso"),
                    (T, "attitude_eso_torque"),
                ]:
                    t = r[field + "_timestamp_sample"]
                    if t and (t not in sent[k] or not 0 <= r["timestamp"] - t <= a.h["input_timeout_us"]):
                        missing_injections.append(r["_row"])
        a.test(
            "E2",
            "诊断源戳来自注入集合",
            "injections.csv",
            "均在集合及时龄内",
            len(missing_injections) if all(sent.values()) else None,
            n,
            FAIL if missing_injections else PASS if all(sent.values()) else IE,
            "不证明回调可用顺序",
            "pairing_audit.csv",
        )
    a.test(
        "C1",
        "可见只读字段",
        "发送或接收记录",
        "模式 0/1，开关关闭，ESO 双输出零",
        len(bad),
        n,
        FAIL if bad else IE if missing or not n else PASS,
        "仅限可见字段，M0 用原始安全标记",
        "safety_audit.csv",
        coverage=(n - missing) / n if n else 0,
    )
    illegal = [
        r
        for r in a.writers
        if r.get("publisher") in ("eso", "/pregme_control", "pregme_control")
        and r.get("topic") != "/eso/pregme/status"
    ]
    unknown = [r for r in a.writers if r.get("publisher", "unknown") in ("unknown", "", None)]
    a.tables["publishers"] = a.writers
    if a.summary.get("commands") or a.summary.get("control_publishers"):
        illegal.append({"event": "publish"})
    if a.life and not any(x.get("event") == "create" and x.get("publisher") == "eso" for x in a.writers):
        a.life = False
    reason = (
        (
            "ESO 写端存在并发送"
            if any(x.get("event") in ("publish", "message") for x in illegal)
            else "ESO 写端存在，未见发送"
        )
        if illegal
        else (
            "记录支持无 ESO 控制写端"
            if a.life and not unknown
            else "消息发布者未知" if unknown else "未观察到控制消息，缺生命周期"
        )
    )
    a.test(
        "C2",
        "全生命周期无 ESO 控制写端",
        "进程首尾及 RMW 创建发送",
        "0",
        len(illegal),
        len(a.writers),
        FAIL if illegal else PASS if a.life and not unknown else IE,
        reason,
        "publishers.csv",
    )
    err = a.info.get("bad_profile") or a.info.get("mixed") or identity_bad
    bound = bool(h.get("identity") and n and all(set(ID) <= r.keys() for r in a.status))
    a.test(
        "D1",
        "P1 摘要、身份及水印",
        "有效 YAML 与逐帧回显",
        "完全一致",
        str(err)[:256] if err else len(identity_bad),
        n,
        FAIL if err else NA if a.kind == "T10" else PASS if bound else IE,
        "T10 仅旧水印" if a.kind == "T10" else "配置文件不能证明测量来源",
        "input_inventory.json",
    )


def sample(r, ch, h):
    pre = ch + "_eso_"
    pos = ch == "position"

    def val(k):
        return r.get(pre + k)

    t = val("timestamp_sample")
    st = val("status")
    dt = val("dt_s")
    inputs = [val(("thrust" if pos else "torque") + "_timestamp_sample")]
    if pos:
        inputs.append(val("attitude_timestamp_sample"))
    violations = []
    active = r.get("active_mode") == 1 and r.get("input_valid") == 1 and r.get("fault_flags") == 0
    vec = [val(k) for k in VECTORS[ch]]
    if st is not None and st not in range(9):
        violations.append("status")
    if not active and (r.get("active_mode") == 0 or r.get("input_valid") == 0 or r.get("fault_flags", 0)):
        if t or dt or any(inputs) or any(np.any(v) for v in vec if v != None):
            violations.append("stale")
    if any(v != None and not np.isfinite(v).all() for v in vec):
        violations.append("nonfinite")
    if t:
        if t > r["timestamp"] or t < 0:
            violations.append("future")
        if any(
            q is not None and (q <= 0 or q > t or (h and t - q > h["match_tolerance_us"])) for q in inputs
        ):
            violations.append("pair")
        if st == 0 and (dt not in (None, 0) or any(np.any(v) for v in vec[1:] if v != None)):
            violations.append("init")
        if (
            st == 1
            and dt != None
            and (
                not np.isfinite(dt)
                or dt <= 0
                or (h and not h["min_dt_us"] - 1e-6 <= dt * 1e6 <= h["max_dt_us"] + 1e-6)
            )
        ):
            violations.append("dt")
        if st not in (None, 0, 1):
            violations.append("invalid_estimate")
    elif t == 0 and (dt or st in (0, 1) or any(inputs) or any(np.any(v) for v in vec if v != None)):
        violations.append("empty")
    valid = bool(
        active
        and t
        and st == 1
        and dt
        and not violations
        and not any(f.startswith(pre) for f in r.get("_nf", []))
    )
    return dict(
        channel=ch,
        row=r["_row"],
        pub_us=r["timestamp"],
        sample_us=t,
        input_us=inputs[0],
        q_us=inputs[1] if pos else None,
        gap_us=t - inputs[0] if t and inputs[0] else None,
        dt_s=dt,
        status=C["eso"][st] if type(st) == int and st in range(9) else None,
        violations=violations,
        integrated=valid,
        h=vec[0],
        innovation=vec[1],
        disturbance=vec[2],
    )


def statuses(a):
    prepare(a)
    safety_checks(a)
    counts = Counter()
    seen = set()
    a.visible = []
    fault = None
    last = {}
    modes = []
    bad = []
    for r in a.status:
        t = r["timestamp"]
        flags = r.get("fault_flags")
        mode = r.get("active_mode")
        seq = r["_row"]
        if not modes or mode != modes[-1][1]:
            modes.append((t, mode))
        reason = r.get("reset_reason_flags", 0)
        if flags is not None:
            counts[flags] += 1
            if (
                r.get("input_valid") is not None
                and bool(r["input_valid"]) != (flags == 0)
                and a.kind != "T10"
            ):
                bad.append(seq)
            keys = (flags, reason, mode, r.get("eso_fault_count"))
            if not fault or keys != last.get("keys"):
                fault = dict(
                    event_id=len(a.tables["fault_events"]) + 1,
                    start_us=t,
                    first_row=seq,
                    mode=mode,
                    flags=flags,
                    causes=decode(flags, "FAULT"),
                    valid=decode(r.get("validity_flags", 0), "VALID"),
                    reset=decode(reason, "Reset"),
                    reset_count=r.get("reset_count"),
                    eso_fault_count=r.get("eso_fault_count"),
                    history_clear=r.get("history_clear"),
                    change=flags ^ last.get("flags", 0),
                    reason=r.get("reason"),
                )
                a.tables["fault_events"].append(fault)
            fault.update(last_us=t, last_row=seq, duration_us=t - fault["start_us"])
            last.update(keys=keys, flags=flags)
        for ch in CHANNELS:
            x = sample(r, ch, a.h)
            if x["violations"] == ["stale"] and a.kind == "T10":
                a.summary.setdefault("legacy_stale", []).append(seq)
            elif x["violations"]:
                bad.append(seq)
            a.tables["pairing_audit"].append(x)
            key = ch, x["sample_us"], r.get("reset_count")
            if x["integrated"] and key not in seen:
                a.visible.append(x)
                seen.add(key)
        if (
            a.kind != "T10"
            and last.get("mode") == mode == 0
            and last.get("updates") != r.get("eso_update_count")
            and "updates" in last
        ):
            bad.append(seq)
        last.update(mode=mode, updates=r.get("eso_update_count"))
    for f in a.tables["fault_events"]:
        if not (f["flags"] or f["reset"]):
            continue
        later = [r for r in a.status if r["_row"] > f["last_row"]]
        for ch in CHANNELS:
            pre = ch + "_eso_"

            def first(st):
                return next(
                    (
                        r["timestamp"]
                        for r in later
                        if r.get(pre + "timestamp_sample")
                        and r.get(pre + "status") == st
                        and r.get("input_valid")
                    ),
                    None,
                )

            it = first(1)
            init = first(0)
            a.tables["recovery"].append(
                dict(
                    event_id=f["event_id"],
                    channel=ch,
                    first_visible_init=init if init and (not it or init < it) else None,
                    first_visible_integral=it,
                    delay_us=it - f["last_us"] if it else None,
                    stale=None,
                    retrust_us=None,
                )
            )
    counters = [r["eso_update_count"] for r in a.status if "eso_update_count" in r]
    delta = counters[-1] - counters[0] if len(counters) > 1 and min(np.diff(counters)) >= 0 else None
    intervals = [r["shadow_status_interval_ns"] for r in a.status if r.get("shadow_status_interval_ns")]
    a.summary.update(
        modes=modes,
        fault_histogram=dict(counts),
        update_delta=delta,
        last_count=counters[-1] if counters else None,
        visible_distinct=len(seen) if any("position_eso_status" in r for r in a.status) else None,
        shadow_interval_ns=distribution(intervals),
        observable_errors=bad[:30],
    )
    a.summary["counter_regressions"] = int(np.sum(np.diff(counters) < 0))
    if a.summary["counter_regressions"]:
        a.test(
            "G4",
            "计数回退",
            "单进程会话",
            "计数不回退",
            a.summary["counter_regressions"],
            len(counters),
            FAIL if a.trace_ok else WARN,
            "缺会话时不能区分重启和回退",
            "pairing_audit.csv",
        )
    applicable = not a.mode0
    pairs = [r for r in a.tables["pairing_audit"] if r["sample_us"]]
    a.test(
        "E1",
        "可见配对与初始化",
        "L1 + P1",
        "无未来、超窗或残留",
        len(bad),
        len(pairs),
        (
            FAIL
            if bad
            else (
                NA
                if not applicable
                else (
                    PASS
                    if pairs
                    and a.h
                    and all(
                        x["status"]
                        and x["input_us"]
                        and (x["channel"] == "attitude" or x["q_us"])
                        and x["dt_s"] is not None
                        for x in pairs
                    )
                    else IE
                )
            )
        ),
        "Mode 0 无积分" if not applicable else "只检查可见端点，状态间隔不作 dt",
        "pairing_audit.csv",
    )
    a.test(
        "G1",
        "失效清空与恢复",
        "逐拍清空及重新初始化",
        "两通道清空、首拍不积分",
        len(bad),
        len(a.tables["recovery"]),
        (
            FAIL
            if bad or any(not x["ok"] for x in a.summary.get("first", []))
            else NA if not applicable else IE
        ),
        "无影子会话" if not applicable else "可见首拍未必为实际首拍，复位计数与历史清空分离",
        "recovery.csv",
    )
