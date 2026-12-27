"""Construct synthetic memory-only K2 fixtures with no ROS initialization.

The Scenario times are offsets in us. Tags are independently expected outcomes
for the host v1.18 guard. The stored raw K1 trace is never overwritten.
"""
from dataclasses import dataclass, field
import struct

from c2k_format import Event, START, TICK, END, UNSUPPORTED
from c2k_oracle import LIMIT

BASE = 1_700_000_000_000_000
STEADY = 10_000_000
T = 2_100_000
SAMPLED = (0, 1, 2, 6, 7)


@dataclass
class Scenario:
    name: str
    events: list = field(default_factory=list)
    tags: dict = field(default_factory=dict)
    expected: dict = field(default_factory=dict)
    now: int = 0
    shift: int = 0

    def add(self, t, i, data=b'', tag='', **expect):
        if t < self.now:
            raise ValueError('synthetic time moved backwards')
        self.now = t
        order = len(self.events)+1
        if tag:
            self.tags[order] = tag
        if expect:
            self.expected[order] = expect
        self.events.append(Event(order, (STEADY+t)*1000, (BASE+t+self.shift)*1000, 0, 0,
                                 UNSUPPORTED, UNSUPPORTED, bytes(24), i, len(data), data))

    def sync(self, t, rtt=1400, protocol=2, off=0, residual=0, stamp_age=1000, remote_age=2000,
             tag='', **expect):
        # CDR1 TimesyncStatus. Reference model decodes with installed ROS definitions.
        wall = BASE+t+self.shift
        est = -BASE+1000000+off
        data = struct.pack('<4sQB7xQqqI', b'\0\1\0\0', wall-stamp_age, protocol, wall-remote_age,
                           est+residual, est, rtt)
        self.add(t, 8, data, tag, **expect)

    def tick(self, t, tag='', **expect):
        self.add(t, TICK, b'', tag, **expect)

    def sample(self, t, i, age=1000, pub_age=None, tag='', **expect):
        wall = BASE+t+self.shift
        raw = bytearray(self.payloads[i])
        pub = wall-(age if pub_age is None else pub_age)
        struct.pack_into('<Q', raw, 4, pub)
        if i in SAMPLED:
            struct.pack_into('<Q', raw, 12, wall-age)
        self.add(t, i, bytes(raw), tag, **expect)

    def feed(self, t, skip=-1, accepted=1):
        for i in range(8):
            if i != skip:
                self.sample(t, i, accepted=accepted)

    def finish(self):
        self.add(self.now+1, END)
        return self


def seeded(name, at=T-100000):
    c = Scenario(name)
    c.add(0, START)
    c.sync(100000, trusted=0)
    c.sync(1100000, trusted=1)
    c.feed(at)
    c.tick(at+1, 'healthy', input_valid=1, mask=255, fault=0)
    return c


def spike_cases():
    for n in (9999, 10000, 10001, 10304, 11877):
        c = seeded('rtt_'+str(n), at=T-2000)
        c.sync(T, rtt=n, residual=-3926, tag='pulse', trusted=int(n < 10000))
        if n < 10000:
            c.tick(T+14000, 'first_tick', input_valid=1, mask=255, fault=0)
        else:
            c.tick(T+14000, 'first_tick', input_valid=0, mask=0, fault=254)
            c.feed(T+14020, accepted=0)
            c.sync(T+14692, rtt=7978, tag='anchor_after_pulse', trusted=0)
            c.feed(T+15000, accepted=0)
            c.tick(T+17000, 'one_only', input_valid=0, mask=0, fault=126)
            c.sync(T+999001, rtt=1493, tag='second', trusted=1)
            c.tick(T+999002, 'no_old_cache', input_valid=0, mask=0, fault=62)
            c.feed(T+1000000)
            c.tick(T+1000100, 'recovered', input_valid=1, mask=255, fault=0)
        yield c.finish()

    for spacing in (99999, 100000, 2500000, 2500001):
        c = seeded('spacing_'+str(spacing))
        c.sync(T, trusted=1)
        c.sync(T+spacing, tag='edge', trusted=int(100000 <= spacing <= 2500000))
        yield c.finish()

    c = seeded('timeout_without_callbacks')
    c.sync(T, trusted=1)
    c.tick(T+2500000, 'limit', trusted=1, mask=0, fault=62)
    c.tick(T+2500001, 'first_over', trusted=0, mask=0, fault=254)
    c.sync(T+2600000, trusted=0)
    c.sync(T+2700000, trusted=1)
    yield c.finish()

    for count in (2, 3, 10):
        c = seeded('repeated_'+str(count))
        for k in range(count):
            t = T+k*1000000
            c.sync(t, rtt=10304, trusted=0)
            c.feed(t+1, accepted=0)
            c.tick(t+2, 'bad_'+str(k+1), mask=0, fault=254 if not k else 126)
        c.sync(t+200000, trusted=0)
        c.sync(t+400000, trusted=1)
        c.tick(t+400001, mask=0, fault=62)
        c.feed(t+405000)
        c.tick(t+405001, input_valid=1)
        yield c.finish()

    for key, kw, trust in [
            ('mavlink', dict(protocol=1), 0), ('unknown', dict(protocol=0), 0),
            ('mixed', dict(protocol=1, rtt=10304), 0),
            ('residual_at', dict(residual=-5000), 1), ('residual_over', dict(residual=-5001), 0),
            ('both', dict(rtt=10304, residual=-5001), 0),
            ('step_at', dict(off=5000), 1), ('step_over', dict(off=5001), 0),
            ('skew_at', dict(remote_age=21000), 1), ('skew_over', dict(remote_age=21001), 0),
            ('age_at', dict(stamp_age=250000, remote_age=250000), 1),
            ('age_over', dict(stamp_age=250001, remote_age=250000), 0),
            ('future', dict(stamp_age=-1), 0), ('bad_sign', dict(off=BASE), 0)]:
        c = seeded(key)
        c.sync(T, tag='pulse', trusted=trust, **kw)
        c.tick(T+1, 'after', mask=255 if trust else 0, input_valid=trust, fault=0 if trust else 254)
        yield c.finish()

    for jump in (5000, 5001, -5000, -5001):
        c = seeded('clock_step_'+str(jump))
        c.shift = jump
        c.tick(T, 'jump', trusted=int(abs(jump) <= 5000))
        yield c.finish()


def queue_cases():
    # Newer than the previous watermark, 155 ms old, within all eight ages.
    # With a delivered spike it precedes the new epoch. With a missing spike the
    # old anchor persists. The comparison does not alter any acceptance code.
    for i in range(8):
        for mode in ('seen', 'missing'):
            c = seeded(f'queue_{mode}_{i}')
            if mode == 'seen':
                c.sync(T, rtt=10304, tag='spike', trusted=0)
                c.tick(T+10000, 'on_loss', mask=0, input_valid=0, fault=254)
            c.sync(T+15000, tag='first', trusted=int(mode == 'missing'))
            c.sync(T+120000, tag='second', trusted=1)
            c.feed(T+150000, skip=i)
            accepted = int(mode == 'missing')
            c.sample(T+150000, i, age=155000, tag='queued', accepted=accepted)
            c.tick(T+150001, 'result', mask=255 if accepted else 255-(1 << i), input_valid=accepted)
            c.sample(T+152000, i, tag='new', accepted=1)
            c.tick(T+152001, 'new_result', mask=255, input_valid=1)
            yield c.finish()

    for i, limit in enumerate(LIMIT):
        for extra in (0, 1, 6945000-limit):
            age = limit+extra
            c = seeded(f'age_{i}_{age}', at=T-900000)
            c.sample(T, i, age=age, pub_age=500 if i in SAMPLED else None,
                     tag='arrival', accepted=int(extra == 0))
            # A sample right at the limit may not remain current another microsecond.
            c.tick(T, 'now', mask=(1 << i) if extra == 0 else 0)
            c.tick(T+1, 'next', mask=0, input_valid=0)
            yield c.finish()

        c = seeded(f'duplicate_{i}', at=T-900000)
        c.sample(T, i, age=limit-1, tag='initial', accepted=1)
        c.sample(T+1, i, age=limit, tag='duplicate', accepted=0)
        c.tick(T+2, 'expired', mask=0)
        yield c.finish()

    for i in (3, 4):
        for off in (-1, 0, 1):
            c = seeded(f'epoch_floor_{i}_{off}')
            c.sync(T, rtt=10304, trusted=0)
            c.tick(T+1, mask=0)
            c.sync(T+15000, trusted=0)  # remote = T+13000
            c.sync(T+120000, trusted=1)
            c.sample(T+150000, i, age=137000-off, tag='floor', accepted=int(off >= 0))
            yield c.finish()


def cases(payloads):
    Scenario.payloads = payloads
    yield from spike_cases()
    yield from queue_cases()


def phase_cases(raw, payloads):
    """Synthetic only. Use last five DDS timings and timer phase as a schedule.

    All eight messages are generated from the isolated fixture. No vehicle
    message or content flag from a bench window is touched. The virtual system
    clock is continuous, source age is fixed at 2 ms for the synthetic inputs.
    """
    Scenario.payloads = payloads
    src = [e for e in raw if e.channel == 8][-5:]
    trigger = src[2].mono
    recovery = T + (src[-1].mono-trigger)//1000
    end = T + (raw[-1].mono-trigger)//1000
    ticks = [T+(e.mono-trigger)//1000 for e in raw if e.channel == TICK and
             e.mono > trigger-T*1000]
    first_check = min(t for t in ticks if t >= T)
    last_good = max(t for t in ticks if t < T)
    estimated0 = struct.unpack_from('<q', src[0].payload, 36)[0]
    observed_sync = []
    for e in src:
        stamp, protocol, remote, obs, est, rtt = struct.unpack('<4xQB7xQqqI', e.payload)
        t = T+(e.mono-trigger)//1000
        observed_sync.append((t, 0, dict(protocol=protocol, rtt=rtt, residual=obs-est,
                                  off=est-estimated0, stamp_age=e.wall//1000-stamp,
                                  remote_age=e.wall//1000-remote)))
    for period in [500000, 509000]:
        for lag in [*range(0, period, 20000), period-1]:
            c = Scenario(f'phase_{period}_{lag}')
            c.add(0, START)
            schedule = observed_sync.copy()
            first_all = []
            for i in range(8):
                step = period if i == 3 else 10000 if i in (2, 6, 7) else 20000
                start = (recovery+lag) % step if i == 3 else 5000
                arrivals = range(start, end+1, step)
                first_all.append(min(t for t in arrivals if t >= recovery))
                schedule.extend((t, 1, i) for t in arrivals)
            healthy = min(t for t in ticks if t >= max(first_all))
            schedule.extend((t, 2, None) for t in ticks)
            for t, key, value in sorted(schedule, key=lambda entry: (entry[0], entry[1])):
                if key == 0:
                    c.sync(t, **value)
                elif key == 1:
                    c.sample(t, value, age=2000)
                elif t == last_good:
                    c.tick(t, 'before', input_valid=1, mask=255)
                elif t == first_check:
                    c.tick(t, 'first_bad', mask=0, fault=254)
                elif first_check < t < healthy:
                    c.tick(t, input_valid=0, trusted=int(t >= recovery))
                elif t == healthy:
                    c.tick(t, 'healthy_again', input_valid=1, mask=255)
                elif t > healthy:
                    c.tick(t, input_valid=1, mask=255)
                else:
                    c.tick(t)
            c.add(end+1, END)
            yield c, dict(period_us=period, status_lag_us=lag, all_channels_after_trust_us=max(first_all)-recovery,
                          first_valid_after_trust_us=healthy-recovery,
                          pulse_to_first_valid_us=healthy-T, unavailable_tick_span_us=healthy-first_check,
                          invalid_ticks=sum(first_check <= t < healthy for t in ticks),
                          time_fault_ticks=sum(first_check <= t < recovery for t in ticks))
