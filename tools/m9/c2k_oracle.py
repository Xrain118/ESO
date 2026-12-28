"""Integer reference model independent of ROS and the C++ implementation.

All public times here are microseconds except the explicit reception/tick ns.
No sorting, filling gaps or offset estimation. Apply the model in take order.
"""
from dataclasses import dataclass
from typing import NamedTuple

LIMIT = (200000, 200000, 200000, 750000, 250000, 200000, 200000, 200000)


class Sync(NamedTuple):
    wall: int
    steady: int
    stamp: int
    remote: int
    observed: int
    estimate: int
    rtt: int
    protocol: int


@dataclass
class Channel:
    stamp: int = 0
    expiry: int = 0
    received_ns: int = 0
    rejected: bool = False
    latched: bool = False
    valid: bool = False


class Oracle:
    def __init__(self):
        self.ready = self.pending = self.reset = False
        self.anchor = None
        self.last = None
        self.floor = 0
        self.clear()
        self.finite = [False]*4
        self.failsafe = False

    def clear(self):
        self.channels = [Channel() for _ in LIMIT]
        self.counters = {}
        self.failsafe = False

    def lose(self, reason):
        if self.ready:
            self.clear()
            self.pending = self.reset = True
        self.ready = False
        self.anchor = None
        return reason

    def discontinuity(self, w, s):
        a = self.anchor
        if w < self.last[0] or s < self.last[1]:
            return 'clock_backwards'
        if s > a.steady + 2500000:
            return 'sync_timeout'
        if abs((w-s) - (a.wall-a.steady)) > 5000:
            return 'clock_step'
        return ''

    def sync(self, x):
        for bad, reason in (
            (x.protocol != 2, 'protocol'), (x.steady <= 0, 'steady'),
            (min(x.stamp, x.remote) <= 0, 'sync_zero'),
            (max(x.stamp, x.remote) > x.wall, 'sync_future'),
            (min(x.stamp, x.remote) < x.wall-250000, 'sync_age'),
            (abs(x.stamp-x.remote) > 20000, 'sync_skew'),
            (not (-x.remote < x.estimate < 0 and -x.remote < x.observed < 0), 'offset_sign'),
            (x.rtt >= 10000, 'rtt'), (abs(x.observed-x.estimate) > 5000, 'residual')):
            if bad:
                return self.lose(reason)
        a = self.anchor
        if a:
            reason = self.discontinuity(x.wall, x.steady)
            if reason:
                return self.lose(reason)
            if min(x.steady-a.steady, x.remote-a.remote, x.stamp-a.stamp) < 100000:
                return self.lose('progress')
            if abs(x.estimate-a.estimate) > 5000:
                return self.lose('estimate_step')
        else:
            self.floor = x.remote
        self.anchor = x
        self.last = (x.wall, x.steady)
        self.ready = a is not None
        return 'trusted' if self.ready else 'first'

    def clock(self, w, s):
        if not self.anchor:
            return 'no_anchor'
        reason = self.discontinuity(w, s)
        if reason:
            return self.lose(reason)
        self.last = (w, s)
        return '' if self.ready else 'one_sync'

    def admit(self, i, pub, stamp, w, ns, valid, finite=True, counters=None, failsafe=False):
        s = ns//1000
        if self.clock(w, s):
            return 'untrusted'
        c = self.channels[i]
        if stamp and stamp == c.stamp:
            return 'duplicate'
        for bad, reason in (
            (not pub or not stamp, 'zero'), (stamp < self.floor, 'pre_epoch'),
            (stamp > pub, 'sample_after_publish'), (pub > w, 'future'),
            (stamp < w-LIMIT[i], 'age')):
            if bad:
                self.pending |= not c.rejected
                c.rejected = True
                return reason
        regression = stamp < c.stamp
        if regression:
            self.pending = True
            if i != 3:
                c.latched = True
                return 'regression'
            self.reset = True
            self.clear()
        self.channels[i] = Channel(stamp, s + LIMIT[i] - (w-stamp), ns, valid=valid)
        if i in (0, 1, 2, 4):
            self.finite[min(i, 3)] = finite
        if i == 3:
            self.failsafe = failsafe
        if counters is not None:
            if self.counters.get(i, counters) != counters:
                self.reset = True
            self.counters[i] = counters
        return 'status_epoch' if regression else 'accepted'

    def tick(self, w, ns):
        s = ns//1000
        self.clock(w, s)
        mask = fault = 0
        time_fault = self.pending or not self.ready
        for i, c in enumerate(self.channels):
            time_fault |= c.rejected or c.latched
            if (c.rejected or c.latched or not self.ready or not c.stamp or
                    not c.received_ns//1000 <= s <= c.expiry or not c.stamp <= w <= c.stamp+LIMIT[i]):
                c.valid = False
            if c.valid:
                mask |= 1 << i
            if i < 5 and (not c.valid or not 0 <= ns-c.received_ns <= 1000*LIMIT[i]):
                fault |= 2 << i
        if time_fault:
            fault |= 64
        if self.reset:
            fault |= 128
        if not all(self.finite):
            fault |= 256
        if self.failsafe:
            fault |= 524288
        self.pending = self.reset = False
        return mask, fault
