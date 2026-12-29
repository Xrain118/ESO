"""Passive observations on the writer thread. No acceptance or control authority."""

from collections import Counter, deque
import math
import statistics

from .topics import CORE, EVENT, PX4, SAMPLED, STATUS, TOPICS

WINDOW = 4096


def percentiles(samples):
    xs = sorted(samples)
    return {
        k: xs[math.ceil(len(xs) * p) - 1] if xs else None
        for k, p in (("p50", 0.50), ("p95", 0.95), ("p99", 0.99), ("max", 1))
    }


class Clock:
    """Independent C2-J observer in microseconds, never feeds ESO or adjusts timestamps."""

    anchor = None
    trusted = False
    floor = None
    last = None

    def continuous(self, w, b):
        if not self.anchor:
            return True
        x, y, *_ = self.anchor
        return (
            w >= self.last[0]
            and b >= self.last[1]
            and b - y <= 2500000
            and abs((w - x) - (b - y)) <= 5000
        )

    def observe(self, w, b, sync=None):
        bad = "" if self.continuous(w, b) else "clock"
        if sync is not None:
            t, u = sync.timestamp, sync.remote_timestamp
            o, e = sync.observed_offset, sync.estimated_offset
            if sync.source_protocol != 2:
                bad = "protocol"
            elif (
                b <= 0
                or not (0 < min(t, u) <= max(t, u) <= w)
                or w - min(t, u) > 250000
                or abs(t - u) > 20000
            ):
                bad = "sync_age"
            elif not (-u < o < 0 and -u < e < 0):
                bad = "offset"
            elif sync.round_trip_time >= 10000 or abs(o - e) > 5000:
                bad = "rtt_or_residual"
            elif self.anchor:
                _, y, s, r, prev = self.anchor
                if min(b - y, t - s, u - r) < 100000 or abs(e - prev) > 5000:
                    bad = "progress_or_step"
            if not bad:
                self.trusted = self.anchor is not None
                if not self.trusted:
                    self.floor = u
                self.anchor = (w, b, t, u, e)
        if bad:
            self.anchor = self.floor = None
            self.trusted = False
        self.last = (w, b)
        return bad


class Stream:
    def __init__(self, topic):
        self.topic = topic
        self.type = TOPICS[topic].split("/")[-1]
        self.hz, self.limit = PX4.get(
            topic.split("/")[-1], (None, 50 if topic == STATUS else None, None)
        )[1:]
        self.gap_ns = int(max(0.25, 2.5 / (self.hz or 1)) * 1e9)
        self.first = self.last = self.stamp = None
        self.down = False
        self.n = 0
        self.intervals = deque(maxlen=WINDOW)
        self.ages = deque(maxlen=WINDOW)
        self.max_age = None
        self.errors = Counter()
        self.sample_n = 0
        self.rate = 0.0

    def gap(self, now, emit):
        if (
            self.last is not None
            and self.topic != EVENT
            and not self.down
            and now - self.last > self.gap_ns
        ):
            self.down = True
            self.errors["gaps"] += 1
            emit("gap", self.topic, {"last_ns": self.last, "limit_ns": self.gap_ns})

    def observe(self, w, b, m, emit, clock):
        self.gap(b, emit)
        flags = []
        if self.last is not None:
            dt = (b - self.last) / 1e6
            self.intervals.append(dt)
            if self.down:
                self.down = False
                emit("recovered", self.topic, {"gap_ms": dt})
            if self.hz and dt * self.hz > 1800:
                self.errors["suspected_skips"] += max(1, round(dt * self.hz / 1000) - 1)
        else:
            self.first = b
            emit("first", self.topic, {})
        self.last = b
        self.n += 1
        pub = m.timestamp
        stamp = m.timestamp_sample if self.type in SAMPLED else pub
        if self.stamp is not None and stamp <= self.stamp:
            flags.append("duplicate" if stamp == self.stamp else "regression")
        self.stamp = stamp
        if not pub or not stamp:
            flags.append("zero")
        elif self.topic.startswith("/fmu/"):
            age = (w // 1000 - stamp) / 1000
            self.ages.append(age)
            self.max_age = age if self.max_age is None else max(age, self.max_age)
            if pub > w // 1000 or stamp > w // 1000:
                flags.append("future")
            if stamp > pub:
                flags.append("sample_after_pub")
            if self.limit and age > self.limit:
                flags.append("old")
            if self.topic in CORE and not clock.trusted:
                flags.append("untrusted")
            elif self.topic in CORE and stamp < clock.floor:
                flags.append("before_epoch")
        return flags

    def snapshot(self, elapsed=None):
        if elapsed:
            self.rate = (self.n - self.sample_n) / elapsed
            self.sample_n = self.n
        result = dict(
            type=TOPICS[self.topic],
            count=self.n,
            hz=self.rate,
            mean_hz=(
                (self.n - 1) * 1e9 / (self.last - self.first)
                if self.last and self.last > self.first
                else None
            ),
            last_ns=self.last,
            gap=self.down,
            errors=dict(self.errors),
        )
        if elapsed is None:
            result.update(
                age_ms=percentiles(self.ages),
                max_age_ms=self.max_age,
                interval_ms=percentiles(self.intervals),
                jitter_ms=statistics.pstdev(self.intervals) if len(self.intervals) > 1 else None,
            )
        return result


class Monitor:
    def __init__(self, emit):
        self.emit = emit
        self.streams = {n: Stream(n) for n in TOPICS}
        self.clock = Clock()
        self.latest = {}
        self.alarms = self.graph_checks = 0
        self.last_graph = None
        self.graph_version = 0
        self.event_publisher_seen = False
        self.last_event = None
        self.sync = None

    def graph(self, nodes, publishers):
        self.graph_checks += 1
        writers = {n: e for n, e in publishers.items() if n.startswith("/fmu/in/") and e}
        if (nodes, publishers) != self.last_graph:
            self.last_graph = (nodes, publishers)
            self.graph_version = self.graph_checks
            self.event_publisher_seen |= any(
                endpoint.get("node") == "/pregme_control" and endpoint.get("type") == TOPICS[EVENT]
                for endpoint in publishers.get(EVENT, [])
            )
            self.emit(
                "graph", "", dict(sample=self.graph_checks, nodes=nodes, publishers=publishers)
            )
            if writers:
                self.alarms += 1
                self.emit("unexpected_writer", "", writers)
            for n, eps in publishers.items():
                if n in TOPICS and (len(eps) > 1 or any(e.get("type") != TOPICS[n] for e in eps)):
                    self.emit("endpoint_warning", n, eps)
        self.latest["unexpected_writers"] = list(writers)
        self.latest["eso_nodes"] = nodes.count("/pregme_control")

    def change(self, name, key, value):
        if self.latest.get(key) != value:
            self.latest[key] = value
            self.emit(key, name, value)

    def observe(self, name, m, w, b):
        stream = self.streams[name]
        kind = stream.type
        sync = m if kind == "TimesyncStatus" else None
        bad = self.clock.observe(w // 1000, b // 1000, sync)
        if sync:
            self.sync = dict(
                protocol=m.source_protocol,
                rtt_us=m.round_trip_time,
                offset_us=m.estimated_offset,
                residual_us=m.observed_offset - m.estimated_offset,
                rejected=bad or None,
            )
            self.emit("timesync", name, self.sync)
        self.change(name, "dds_trusted", self.clock.trusted)
        flags = stream.observe(w, b, m, self.emit, self.clock)
        if bad:
            flags.append(bad)
        if name in (STATUS, EVENT):
            unsafe = m.requested_mode != 0 or m.active_mode != 0
            if name == STATUS:
                zero = not any((*m.thrust_setpoint_frd, *m.torque_setpoint_frd))
                unsafe |= m.output_enabled or m.offboard_preparing or not zero
                self.change(
                    name,
                    "eso",
                    dict(
                        requested_mode=m.requested_mode,
                        active_mode=m.active_mode,
                        output_enabled=m.output_enabled,
                        offboard_preparing=m.offboard_preparing,
                        zero_outputs=zero,
                        input_valid=m.input_valid,
                        fault_flags=m.fault_flags,
                        validity_flags=m.validity_flags,
                    ),
                )
            else:
                if self.last_event is not None and m.event_sequence != self.last_event + 1:
                    flags.append("event_discontinuity")
                self.last_event = m.event_sequence
                self.emit(
                    "safety_event",
                    name,
                    dict(
                        seq=m.event_sequence,
                        reason=m.reason,
                        fault_flags=m.fault_flags,
                        level=m.level,
                    ),
                )
            if unsafe:
                flags.append("mode_violation")
                self.alarms += 1
                self.emit(
                    "mode_violation", name, dict(active=m.active_mode, requested=m.requested_mode)
                )
        elif kind == "VehicleStatus":
            self.change(
                name,
                "vehicle",
                {
                    k: getattr(m, k)
                    for k in (
                        "system_id",
                        "component_id",
                        "system_type",
                        "arming_state",
                        "nav_state",
                        "pre_flight_checks_pass",
                        "failsafe",
                        "hil_state",
                    )
                },
            )
        elif kind == "VehicleLocalPosition":
            valid = all((m.xy_valid, m.z_valid, m.v_xy_valid, m.v_z_valid)) and all(
                math.isfinite(v) for v in (m.x, m.y, m.z, m.vx, m.vy, m.vz)
            )
            self.change(name, "position_valid", valid)
            if not valid:
                flags.append("invalid_position")
        elif kind == "ControlAllocatorStatus":
            self.change(
                name,
                "allocator",
                {
                    k: getattr(m, k)
                    for k in (
                        "torque_setpoint_achieved",
                        "thrust_setpoint_achieved",
                        "motor_stop_mask",
                        "handled_motor_failure_mask",
                        "actuator_group_preflight_check_active",
                    )
                },
            )
            if not (m.torque_setpoint_achieved and m.thrust_setpoint_achieved):
                flags.append("allocation_unachieved")
        elif kind == "VehicleLandDetected":
            self.change(name, "landed", m.landed)
        stream.errors.update(flags)
        return "|".join(flags)
