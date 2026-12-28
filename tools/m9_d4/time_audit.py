"""Event-time replay of the D0 guard. No clock alignment from traffic."""

from collections import Counter, deque
from .contract import (
    A,
    D0,
    F,
    FAIL,
    H,
    HERE,
    IE,
    P,
    PASS,
    PRIMARY,
    Q,
    R,
    REQ,
    S,
    T,
    TOPICS,
    US,
    V,
    W,
    WARN,
    Y,
    check,
    defaultdict,
    np,
)


def source(r):
    return r.get("timestamp_sample") if r["topic"] in PRIMARY else r["timestamp"]


def limit(k, mode, h):
    return {S: 750000, A: 250000, R: 200000}.get(k, h.get("input_timeout_us", 150000) if mode else 200000)


def content(k, r):
    if k not in REQ or REQ[k] - r.keys():
        return "missing"
    if k == H:
        return ""
    if any(not np.isfinite(r[f]).all() for f in REQ[k]):
        return "nonfinite"
    if k == V and not all(r[f] for f in ("xy_valid", "z_valid", "v_xy_valid", "v_z_valid")):
        return "position_velocity"
    if k == Q:
        n = np.float32(0)
        for x in np.asarray(r["q"], np.float32):
            n += x * x
        if not np.float32(0.81) <= n <= np.float32(1.21):
            return "quaternion"
    if k == A:
        why = [
            f
            for f in (
                "motor_stop_mask",
                "handled_motor_failure_mask",
                "actuator_group_preflight_check_active",
            )
            if r[f]
        ]
        why.extend(f for f in ("torque_setpoint_achieved", "thrust_setpoint_achieved") if not r[f])
        return "|".join(why)
    if k == S:
        if r["failsafe"]:
            return "failsafe"
        if r["arming_state"] not in (1, 2):
            return "arming_state"
    if k == F and (any(r["xyz"][:2]) or not -1 <= r["xyz"][2] <= 0):
        return "thrust"
    if k == T and max(map(abs, r["xyz"])) > 1:
        return "torque"
    return ""


class Guard:
    def __init__(self):
        self.anchor = None
        self.ready = False
        self.epoch = 0
        self.high = {}
        self.current = {}
        self.floor = 0
        self.lost = None
        self.retrust = []
        self.losses = 0

    def lose(self, b):
        if self.ready:
            self.losses += 1
            self.lost = b
            self.high.clear()
            self.current.clear()
        self.ready = False
        self.anchor = None

    def continuous(self, w, b):
        if not self.anchor:
            return True
        x, y, *_ = self.anchor
        return (
            w >= self.last[0]
            and b >= self.last[1]
            and b - y <= US["continuity"]
            and abs(w - x - (b - y)) <= 5000
        )

    def observe(self, r):
        w, b, s = r["wall_us"], r["steady_us"], r["timestamp"]
        u, o, e, d = (
            r[k] for k in ("remote_timestamp", "observed_offset", "estimated_offset", "round_trip_time")
        )
        bad = ""
        if r["source_protocol"] != US["protocol"]:
            bad = "protocol"
        elif b <= 0 or min(s, u) <= 0 or max(s, u) > w or w - min(s, u) > 250000 or abs(s - u) > 20000:
            bad = "sync_age"
        elif not (-u < o < 0 and -u < e < 0):
            bad = "offset"
        elif not 0 <= d < US["rtt_exclusive"]:
            bad = "RTT"
        elif abs(o - e) > US["tolerance"]:
            bad = "residual"
        elif self.anchor:
            _, y, t, v, i = self.anchor
            if not self.continuous(w, b):
                bad = "clock"
            elif min(b - y, s - t, u - v) < 100000:
                bad = "progress"
            elif abs(e - i) > 5000:
                bad = "step"
        if bad:
            self.lose(b)
            return bad
        if self.anchor:
            if not self.ready:
                self.epoch += 1
                if self.lost is not None:
                    self.retrust.append(b - self.lost)
                    self.lost = None
            self.ready = True
        else:
            self.floor = u
        self.anchor = (w, b, s, u, e)
        self.last = w, b
        return "trusted" if self.ready else "pending"

    def accept(self, r, cap):
        w, b, k = r["wall_us"], r["steady_us"], r["topic"]
        if not self.continuous(w, b):
            self.lose(b)
        if not self.ready:
            return "untrusted"
        self.last = w, b
        t = source(r)
        old = self.high.get(k, 0)
        if t and old == t:
            return "duplicate"
        self.current.pop(k, None)
        if not t:
            return "zero"
        if t < self.floor:
            return "epoch"
        if t > r["timestamp"]:
            return "sample_after_pub"
        if r["timestamp"] > w:
            return "future"
        if w - t > cap:
            return "old"
        if t < old:
            if k == S:
                self.lose(b)
            return "regression"
        self.high[k] = t
        r["_expiry"] = (t + cap, b + cap - (w - t), b)
        self.current[k] = r
        return "accepted"


def alive(r, w, b):
    x, y, z = r["_expiry"]
    return w <= x and z <= b <= y


def select(history, t, window):
    return next((r for r in reversed(history) if 0 <= t - source(r) <= window), None)


class Mirror:
    """D0 callback sequence including timer latches, dual history and previous hold."""

    def __init__(self, h):
        self.g = Guard()
        self.h = h
        self.mode = 0
        self.reset = 0
        self.timing = False
        self.order = set()
        self.counts = {}
        self.updates = 0
        self.faults = 0
        self.resets = 0
        self.failsafe = False
        self.nonfinite = set()
        self.clears = 0
        self.restart(0)

    def restart(self, w):
        self.hist = {k: deque(maxlen=64) for k in (Q, F, T)}
        self.held = {}
        self.running = False
        self.floor = w
        self.clears += 1

    def evaluate(self, w, b):
        g = self.g
        for k, r in list(g.current.items()):
            if not alive(r, w, b):
                g.current.pop(k)
        required = {V, Q, W, S, A} | ({F, T} if self.mode else set())
        ok = (
            g.ready
            and not (self.reset or self.order or self.failsafe or self.nonfinite & required)
            and required <= g.current.keys()
        )
        if self.running and (
            not ok or not all(alive(q, w, b) for group in self.held.values() for q in group)
        ):
            self.timing |= ok
            self.faults += 1
            self.restart(w)
        return ok

    def feed(self, r):
        k, w, b = r["topic"], r["wall_us"], r["steady_us"]
        g = self.g
        losses = g.losses

        def epoch():
            self.restart(w)
            self.reset |= 32
            self.resets += 1
            self.counts.clear()
            self.failsafe = False
            self.nonfinite.clear()
            self.order.clear()

        if k == "mode":
            if self.mode != r["mode"]:
                self.mode = r["mode"]
                self.restart(w)
                g.current.clear()
            return "mode"
        if k == Y:
            status = g.observe(r)
        else:
            if not g.continuous(w, b):
                g.lose(b)
            if g.anchor:
                g.last = w, b
        if losses != g.losses:
            epoch()
        ok = self.evaluate(w, b)
        if k == Y:
            return status
        if k in ("tick", H):
            r["_valid"] = ok and not self.timing
            r["_ends"] = {key: v[0].get("_row", v[0].get("seq")) for key, v in self.held.items()}
            r["_mask"] = sum(1 << TOPICS.index(i) for i in g.current)
            flags = 0
            for name, bit in [(V, 2), (Q, 4), (W, 8), (S, 16), (A, 32), (F, 4096), (T, 8192)]:
                if name not in g.current and (name not in (F, T) or self.mode):
                    flags |= bit
            if self.order or not g.ready:
                flags |= 64
            if self.reset:
                flags |= 128
            if self.nonfinite & ({V, Q, W, A} | ({F, T} if self.mode else set())):
                flags |= 256
            if self.failsafe:
                flags |= 524288
            if self.timing:
                flags |= 134217728
            r["_faults"] = flags
            r["_reset"] = self.reset
            r["_counts"] = (self.updates, self.faults, self.resets)
            self.reset = 0
            self.timing = False
            self.order.discard("event")
            return "tick"
        result = g.accept(r, limit(k, self.mode, self.h))
        if result in ("duplicate", "untrusted"):
            return result
        if losses != g.losses:
            epoch()
        elif result != "accepted":
            self.order.update((k, "event"))
        else:
            self.order.discard(k)
            if k in (Q, V):
                keys = ["quat"] if k == Q else ["xy", "z", "vxy", "vz"]
                counts = [r[i + "_reset_counter"] for i in keys]
                if self.counts.get(k, counts) != counts:
                    self.reset |= (
                        16
                        if k == Q
                        else sum(1 << j for j, v in enumerate(counts) if v != self.counts[k][j])
                    )
                    self.resets += 1
                self.counts[k] = counts
            invalid = content(k, r)
            self.nonfinite.discard(k)
            if invalid == "nonfinite":
                self.nonfinite.add(k)
            if k == S:
                self.failsafe = bool(r["failsafe"])
            if invalid and not (k == S and r["arming_state"] in (1, 2)):
                g.current.pop(k, None)
        ok = self.evaluate(w, b)
        if not self.mode or not ok or self.timing or k not in g.current or source(r) < self.floor:
            return result
        self.running = True
        if k in self.hist:
            self.hist[k].append(r)
        if k not in (V, W) or not all(self.hist.values()):
            return result
        t = source(r)
        picked = [
            select(self.hist[i], t, self.h["match_tolerance_us"]) for i in ((F, Q) if k == V else (T,))
        ]
        prev = self.held.get(k)
        dt = t - source(prev[0]) if prev else 0
        if any(not q or not alive(q, w, b) for q in picked) or (
            prev and not self.h["min_dt_us"] <= dt <= self.h["max_dt_us"]
        ):
            self.restart(w)
            self.timing = True
            self.faults += 1
            return "pair_or_dt"
        self.held[k] = [r, *picked]
        self.updates += int(bool(prev))
        r["_update_count"] = self.updates
        r["_pair"] = (picked, prev, dt)
        return "integrated" if prev else "initialized"


def distribution(v):
    return list(np.percentile(v, [50, 95, 99, 100], method="inverted_cdf")) if len(v) else None


def audit_time(a):
    streams = defaultdict(list)
    rows = a.rows
    supplied = all("steady_us" in r and "wall_us" in r for r in rows)
    full = (
        a.clock_exact
        and supplied
        and bool(a.h)
        and all(not (REQ.get(r["topic"], set()) - r.keys()) for r in rows)
    )
    trace = (
        full
        and bool(a.evidence.get("session"))
        and all(
            r.get("seq") == i
            and r.get("session") == a.evidence.get("session")
            and "epoch" in r
            and "decision" in r
            for i, r in enumerate(rows, 1)
        )
        and a.evidence.get("last_seq") == len(rows)
        and not a.issues
    )
    m = Mirror(a.h)
    m.mode = a.info.get("initial_mode", 0)
    guard = m.g
    wrong = []
    anomalies = []
    for i, r in enumerate(rows, 1):
        k = r["topic"]
        r["_row"] = i
        t = source(r)
        decision = None
        if full and k in TOPICS + ("mode", "tick"):
            start = m.clears
            decision = m.feed(r)
            r["_cleared"] = m.clears > start
            if trace and "history_clear" in r and bool(r["history_clear"]) != r["_cleared"]:
                wrong.append(i)
            if trace and k == H and (r["requested_mode"] != m.mode or r["active_mode"] != m.mode):
                wrong.append(i)
            if trace and (
                r["decision"] != decision or r["epoch"] != guard.epoch or r.get("mode") != m.mode
            ):
                wrong.append(i)
            if (
                trace
                and k == H
                and (
                    r["fault_flags"] != r["_faults"]
                    or r["input_valid"] != r["_valid"]
                    or r["validity_flags"] != r["_mask"]
                    or r["_counts"] != (r["eso_update_count"], r["eso_fault_count"], r["reset_count"])
                    or r["reset_reason_flags"] != r["_reset"]
                )
            ):
                wrong.append(i)
        elif a.kind == "M0" or (supplied and a.clock_exact):
            if k == Y and not content(k, r):
                decision = guard.observe(r)
            elif k in TOPICS[:8]:
                decision = guard.accept(r, limit(k, 0 if a.kind == "M0" else 1, a.h))
        r["_ready"] = guard.ready
        if r.get("warmup"):
            continue
        if full and k in TOPICS[:8]:
            r["_limit"] = limit(k, m.mode, a.h)
        streams[k].append(r)
        if full:
            a.tables["callbacks"].append(
                dict(
                    row=i,
                    wall_us=r["wall_us"],
                    steady_us=r["steady_us"],
                    topic=k,
                    mode=m.mode,
                    clear=r.get("_cleared"),
                    epoch=guard.epoch,
                    trusted=guard.ready,
                    decision=decision,
                    updates=m.updates,
                    faults=m.faults,
                    resets=m.resets,
                )
            )
        if k not in TOPICS[:9]:
            continue
        if decision not in (None, "accepted", "initialized", "integrated", "trusted", "pending") or r.get(
            "_bad"
        ) not in (None, "", "missing"):
            anomalies.append(
                dict(row=i, topic=k, timestamp=r["timestamp"], reason=decision, content=r.get("_bad"))
            )
        if decision:
            r["_decision"] = decision
            a.tables["guard"].append(
                dict(
                    row=i,
                    topic=k,
                    decision=decision,
                    epoch=guard.epoch,
                    ready=guard.ready,
                    steady_us=r.get("steady_us"),
                    budget_us=r["_expiry"][1] - r["steady_us"] if "_expiry" in r else None,
                )
            )
    a.tables["anomalies"] = anomalies
    if full and not trace and a.evidence.get("last_seq") and len(rows) != a.evidence["last_seq"]:
        a.issues.append("内部序号与尾记录不符")
    a.full = full
    a.trace_ok = trace
    a.summary.update(
        guard_mismatch=wrong[:50],
        trust_losses=guard.losses if guard.epoch else None,
        retrust_us=guard.retrust,
    )
    a.test(
        "B1",
        "双钟守护和门控",
        "L3 序号与节点决策",
        "逐事件相符",
        len(wrong) if trace else None,
        len(rows),
        FAIL if wrong else PASS if trace and guard.epoch else IE,
        "外部记录不证明内部双钟" if not trace else "逐事件比较",
        "guard.csv",
    )
    for k in dict.fromkeys((*TOPICS, *streams)):
        rr = streams[k]
        n = len(rr)
        sources = [source(r) for r in rr if source(r) != None]
        delta = np.diff(sources)
        positive = delta[delta > 0]
        period = np.median(positive) if len(positive) else None
        mapped = (
            a.kind in ("M0", "D0", "D3")
            or a.clock_exact
            or a.evidence.get("domain") == "agent_us"
            and a.identity != "unknown"
        )
        ages = [r["wall_us"] - source(r) for r in rr if mapped and "wall_us" in r and source(r) != None]
        if n and k in TOPICS[:8]:
            for r in rr:
                src = source(r)
                pub = r["timestamp"]
                reason = (
                    "missing_source"
                    if src is None
                    else (
                        "zero"
                        if src <= 0
                        else (
                            "sample_after_pub"
                            if src > pub
                            else (
                                "future"
                                if mapped and pub > r.get("wall_us", pub)
                                else "publication_age" if pub - src > limit(k, 0, a.h) else None
                            )
                        )
                    )
                )
                if reason:
                    anomalies.append(dict(row=r["_row"], topic=k, timestamp=pub, reason=reason))
        key = next(
            (
                j
                for j in ("steady_us", "receipt_us", "bag_ns", "wall_us")
                if n and all(j in r for r in rr)
            ),
            None,
        )
        rx = np.diff([r[key] for r in rr]) / (1000 if key == "bag_ns" else 1) if key else []
        missing = (
            sorted(set().union(*(REQ.get(k, set()) - r.keys() for r in rr)))
            if n
            else sorted(REQ.get(k, set()))
        )
        reasons = Counter(r.get("_decision") for r in rr)
        cap = limit(k, 0 if a.kind == "M0" else 1, a.h) if k in TOPICS[:8] else 250000 if k == Y else None
        gap = np.flatnonzero(delta > P["gap_periods"] * period) if period else []
        invalid = [
            r.get("_bad") not in (None, "", "missing")
            or r.get("_decision") not in (None, "trusted", "accepted", "initialized", "integrated")
            for r in rr
        ]
        last = longest = 0
        for j, r in enumerate(rr):
            if invalid[j]:
                if j == 0 or not invalid[j - 1]:
                    last = r["timestamp"]
                longest = max(longest, rr[min(j + 1, n - 1)]["timestamp"] - last)
        for j in gap:
            a.tables["gaps"].append(
                dict(topic=k, start_us=sources[j], end_us=sources[j + 1], period_us=period)
            )
        entry = dict(
            topic=k,
            n=n,
            start_us=sources[0] if sources else None,
            end_us=sources[-1] if sources else None,
            hz=(
                (len(sources) - 1) * 1e6 / (sources[-1] - sources[0])
                if sources and sources[-1] > sources[0]
                else None
            ),
            period_us=distribution(delta),
            receive_basis=key,
            receive_period_us=distribution(rx),
            age_us=distribution(ages),
            over=(
                sum(
                    r["wall_us"] - source(r) > r.get("_limit", cap)
                    for r in rr
                    if source(r) != None and "wall_us" in r
                )
                if ages and cap and a.kind != "D0"
                else None
            ),
            future=(
                sum(
                    max(source(r), r["timestamp"]) > r["wall_us"]
                    for r in rr
                    if source(r) != None and "wall_us" in r
                )
                if ages
                else None
            ),
            duplicate=int((delta == 0).sum()),
            regression=int((delta < 0).sum()),
            zero=sources.count(0),
            gap_events=len(gap),
            missing=missing,
            field_complete=sum(not (REQ.get(k, set()) - r.keys()) for r in rr) / n if n else None,
            nonfinite=sum(bool(r.get("_nf")) for r in rr),
            coverage=sum(not x for x in invalid) / n if n else 0.0,
            longest_invalid_us=longest if n else None,
            losses=a.summary["trust_losses"],
            retrust_us=guard.retrust,
        )
        a.tables["time_audit"].append(entry)
    sync = [r for r in streams[Y] if not (REQ[Y] - r.keys())]
    if sync:
        for r in sync:
            problems = []
            if r["source_protocol"] != 2:
                problems.append("protocol")
            if r["round_trip_time"] >= 10000:
                problems.append("RTT")
            if abs(r["observed_offset"] - r["estimated_offset"]) > 5000:
                problems.append("residual")
            if problems:
                anomalies.append(dict(row=r["_row"], topic=Y, timestamp=r["timestamp"], reason=problems))
        seq = [[r["round_trip_time"], r["observed_offset"] - r["estimated_offset"]] for r in sync]
        a.plot("sync", [r["timestamp"] * 1e-6 for r in sync], seq, ["RTT", "残差"], "μs")
        a.summary["DDS"] = dict(
            n=len(sync),
            max_abs_us=np.abs(seq).max(0),
            max_step_us=max(map(abs, np.diff([r["estimated_offset"] for r in sync])), default=None),
        )
    a.test(
        "B3",
        "可见输入异常",
        "可用源戳或接收时序",
        "逐条记录",
        len(anomalies),
        sum(len(streams[k]) for k in TOPICS[:9]),
        WARN if anomalies else IE if not all(streams[k] for k in TOPICS[:9]) else PASS,
        "异常事件不直接证明违规使用。缺少映射时仅检查源内次序",
        "anomalies.csv",
    )
    a.streams = streams
    oracle(a)


def oracle(a):
    """External subscription clocks yield an oracle comparison, not node evidence."""
    import subprocess

    if not (a.kind == "M0" or getattr(a, "full", False)):
        return
    src = HERE / "guard.cpp"
    exe = a.out / "guard_oracle"
    ctrl = D0 / "src/pregme_control/include"
    core = D0 / "src/pregme_core/include"
    for p in (
        src,
        ctrl / "pregme_control/source_time_guard.hpp",
        core / "pregme_core/timestamp_tracker.hpp",
    ):
        a.file(p)
    subprocess.run(["g++", "-O2", "-std=c++17", "-I", ctrl, "-I", core, src, "-o", exe], check=True)
    rows = []
    lines = []
    for r in a.rows:
        k = r["topic"]
        if k not in TOPICS + ("tick",) or (k == H and a.kind == "M0"):
            continue
        j = TOPICS.index(k) if k in TOPICS else 9
        vals = [j, r["wall_us"], r["steady_us"], source(r), r["timestamp"], r.get("_limit", 200000)]
        vals.extend(
            r.get(f, 0)
            for f in (
                "remote_timestamp",
                "observed_offset",
                "estimated_offset",
                "round_trip_time",
                "source_protocol",
            )
        )
        lines.append(" ".join(map(str, vals)))
        rows.append(r)
    obs = subprocess.run(
        [exe], input="\n".join(lines) + "\n", text=True, capture_output=True, check=True
    ).stdout.splitlines()
    check(len(obs) == len(rows), "守护桥记录截断")
    mismatches = []
    for r, line in zip(rows, obs):
        if r.get("warmup"):
            continue
        ready, code, current = line.split()
        k = r["topic"]
        decoded = r.get("_decision")
        expect = decoded
        if decoded in ("accepted", "initialized", "integrated", "pair_or_dt"):
            expect = "accept"
        if decoded in ("zero", "future", "epoch", "sample_after_pub", "old"):
            expect = "reject"
        if int(ready) != r.get("_ready") or (
            k in TOPICS[:8] and (code != expect or (code == "accept" and current != "1"))
        ):
            mismatches.append(r["_row"])
    a.summary["guard_oracle"] = dict(n=len(rows), difference=mismatches[:30])
    a.test(
        "B2",
        "C++ 与 Python 时间守护交叉",
        "同序双钟事件",
        "0 差异",
        len(mismatches),
        len(rows),
        FAIL if mismatches else PASS,
        "含建信前导。非节点时钟只验证算子",
        "guard.csv",
    )
