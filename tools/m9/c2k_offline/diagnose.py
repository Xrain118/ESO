"""K2 diagnostics from immutable recorded data. Integer microseconds unless marked ns.

The client t0/t3 inversion is local to PX4. Only feasibility intervals, never an
assumed exact wall-clock shift, are used for the directional timing argument.
"""
from collections import Counter
import csv
import hashlib
import json
from pathlib import Path
import statistics
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from c2k_format import read_events, check
from c2k_audit import px4_exchange, decode, schema
from c2k_oracle import Sync
from c2k_replay import stats

BAUD = 921600
WINDOW_US = 2_100_000
DRIFTS = (50, 200, 500, 1000, 2000, 5000)


def read(path):
    return json.loads(path.read_bytes())


def save(path, obj):
    path.write_text(json.dumps(obj, indent=2, allow_nan=False)+'\n')


def save_csv(path, rows):
    with path.open('x', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=rows[0].keys(), lineterminator='\n')
        writer.writeheader()
        writer.writerows(rows)


def exchange(stamp, remote, obs, estimate, rtt, protocol):
    # Works for DDS with negative client-minus-Agent offset. No received stamp
    # synthesis for ULog. Its 'timestamp' is in FC time, unlike the K1 bridge.
    x = Sync(0, 0, stamp, remote, obs, estimate, rtt, protocol)
    t0, t3 = px4_exchange(x)
    return dict(t0=t0, t3=t3, remote=remote, rtt=rtt, observed=obs, estimated=estimate,
                residual=obs-estimate, lo=remote-t3, hi=remote-t0)


def segment_bounds(rows, i, ppm):
    """Feasible time spent before the Agent transmit field, measured on client clock.

    Given r=Agent transmit timestamp and a,b=FC origin and processing, at the
    stamping point d=Agent-FC lies in [r-b, r-a]. Expand nearby intervals by
    the drift allowance with a conservative distance between exchanges and
    two microseconds of rounding. Empty bounds are an inconsistency, not data.
    """
    z = rows[i]
    neighbors = [x for x in rows[max(i-8, 0):i+9] if x is not z
                 and abs(x['t0']-z['t0']) <= WINDOW_US]
    if not neighbors:
        return None
    low, high = z['lo'], z['hi']
    for x in neighbors:
        delta = max(abs(z['t3']-x['t0']), abs(z['t0']-x['t3']))
        padding = 2+(delta*ppm+999999)//1_000_000
        low = max(low, x['lo']-padding)
        high = min(high, x['hi']+padding)
    if low > high:
        return None
    return max(0, z['hi']-high-1), min(z['rtt'], z['hi']-low+1)


def with_bounds(points):
    for i, x in enumerate(points):
        for ppm in DRIFTS:
            bounds = segment_bounds(points, i, ppm)
            x[f'pre_min_{ppm}ppm'], x[f'pre_max_{ppm}ppm'] = bounds or (None, None)
        if i:
            prev = points[i-1]
            x.update(origin_spacing=x['t0']-prev['t0'], wait_after_reply=x['t0']-prev['t3'],
                     estimate_step=x['estimated']-prev['estimated'])
        else:
            x.update(origin_spacing=None, wait_after_reply=None, estimate_step=None)


def occupancy(rows, t0, fifo, margin=100):
    """Conditional capacity bound, not a measured queue size.

    Count only known uCDR bytes. If ordered, a suffix cannot start ahead of
    its first publication. Otherwise all packets whose publication is no
    earlier than a given time are counted. Assume the previous reported
    bridge estimate applied, with 'margin' us of additional early start.
    """
    candidates = []
    for i, x in enumerate(rows):
        pub = x['pub_fc']
        selected = rows[i:] if fifo else [r for r in rows if r['pub_fc'] >= pub]
        need = sum(r['payload_bytes'] for r in selected)*10*1_000_000//BAUD
        candidates.append(need-max(0, t0-pub+margin))
    return max([0, *candidates])


def recorded(src, out):
    path = src/'gate/events.bin'
    expected = 'c28027deb1cc67609a058268fb374fd2a4c0b99096181046ba74db270c4cf559'
    check(hashlib.sha256(path.read_bytes()).hexdigest() == expected, 'unexpected K1 recording')
    wire = read(src/'wire.json')
    widths = [s['payload_bytes'] for s in wire['inputs'].values()]
    check(widths == [216, 49, 40, 83, 61, 64, 28, 28], 'PX4 writer sizes')
    fields = schema(src/'schema/TimesyncStatus.msg')
    events = list(read_events(path))
    start = events[0].mono
    data = sorted([e for e in events if e.channel < 8], key=lambda e: e.source)
    check(len(data) == 15016 and all(e.source > 0 and e.source <= e.wall and
          0 <= e.length-4-widths[e.channel] <= 3 for e in data), 'RMW or length')
    points, near = [], []
    for e in (e for e in events if e.channel == 8):
        m = decode(fields, e.payload)
        z = exchange(m.timestamp, m.remote_timestamp, m.observed_offset,
                     m.estimated_offset, m.round_trip_time, m.source_protocol)
        prev = points[-1] if points else None
        z.update(n=len(points)+1, order=e.order, elapsed_ns=e.mono-start, stamp=m.timestamp,
                 seq=e.publication, fc_pub_minus_t3=m.timestamp+z['estimated']-z['t3'],
                 agent_stamp_to_write_ns=e.source-z['remote']*1000,
                 write_to_take_ns=e.wall-e.source, receive_to_take_ns=e.wall-e.received,
                 callback_gap_ns=e.mono-start-prev['elapsed_ns'] if prev else None)
        points.append(z)
        for width in (250, 500, 1000, 2000):
            stamp = z['remote']*1000
            prior = [b for b in data if 0 <= stamp-b.source <= width*1000]
            z[f'business_bytes_{width}us'] = sum(widths[b.channel] for b in prior)
            if width != 500:
                continue
            batch = []
            for b in prior:
                pub = int.from_bytes(b.payload[4:12], 'little')
                batch.append(dict(sync=z['n'], event=b.order, channel=b.channel,
                    payload_bytes=widths[b.channel], publication=pub,
                    pub_fc=pub+prev['estimated'] if prev else None,
                    pub_rel_t0=pub+prev['estimated']-z['t0'] if prev else None,
                    agent_write_rel_remote_ns=b.source-stamp,
                    take_rel_remote_ns=b.wall-stamp))
            near.extend(batch)
            z['group_count'] = len(prior)
            z['group_write_span_ns'] = prior[-1].source-prior[0].source if prior else None
            z['payload_floor_us'] = occupancy(batch, z['t0'], False) if prev else None
            z['payload_fifo_us'] = occupancy(batch, z['t0'], True) if prev else None
            z['payload_fifo_1ms_us'] = occupancy(batch, z['t0'], True, margin=1000) if prev else None
    with_bounds(points)
    check(len(points) == 30 and [x['order'] for x in points if x['rtt'] >= 10000] == [16924],
          'window mismatch')
    for x in points:
        check(0 <= x['fc_pub_minus_t3'] <= 10, 'unexpected client publication lag')
        check(x['pre_min_500ppm'] is not None, 'inconsistent 500 ppm bound')
    save_csv(out/'exchanges.csv', points)
    save_csv(out/'preceding_writes.csv', near)
    z, q, last = points[27:]
    check(z['t3']-q['t0'] == 145 and q['t0']-z['t0'] == 10159, 'overlap')
    check(z['group_count'] == 7 and z['business_bytes_500us'] == 486, 'pre-spike batch')
    groups = {}
    for width in (250, 500, 1000, 2000):
        key = f'business_bytes_{width}us'
        groups[width] = [dict(range=name, n=len(group), rtt_us=stats(p['rtt'] for p in group),
                              ids=[p['n'] for p in group]) for name, group in
                         [('empty', [p for p in points if not p[key]]),
                          ('1_to_399', [p for p in points if 0 < p[key] < 400]),
                          ('at_least_400', [p for p in points if p[key] >= 400])]]
    return dict(raw_sha256=expected, n=len(points), near=groups,
                worst=z, adjacent=q, next=last,
                all_t0_to_t3_us=stats(p['rtt'] for p in points),
                fc_pub_minus_t3_us=stats(p['fc_pub_minus_t3'] for p in points),
                processing_to_next_request_us=stats(p['wait_after_reply'] for p in points[1:]),
                negative_waits=[p['n'] for p in points[1:] if p['wait_after_reply'] < 0],
                preceding_messages=[x for x in near if x['sync'] == 28],
                invalid_bounds={ppm: sum(x[f'pre_min_{ppm}ppm'] is None for x in points) for ppm in DRIFTS})


def historical(src, out):
    meta = read(src/'history_index.json')
    groups = [[] for m in meta]
    with (src/'history.csv').open() as f:
        for row in csv.DictReader(f):
            r = {k: int(v) for k, v in row.items()}
            items = groups[r['log']]
            check(len(items) == r['index'], 'historical order')
            x = exchange(r['timestamp'], r['remote_timestamp'], r['observed_offset'],
                         r['estimated_offset'], r['round_trip_time'], r['source_protocol'])
            items.append(dict(log=r['log'], index=r['index'], **x, fc_pub_minus_t3=r['timestamp']-x['t3']))
    results, high = [], []
    for m, xs in zip(meta, groups, strict=True):
        check(len(xs) == m['samples'] and
              all(a['t0'] < b['t0'] for a, b in zip(xs, xs[1:])), 'historical coverage')
        with_bounds(xs)
        bad = [x for x in xs if x['rtt'] >= 10000]
        high += bad
        results.append(dict(log=m['unique_id'], name=m['file'], hil=m['initial']['SYS_HITL'],
                            n=len(xs), rtt_us=stats(x['rtt'] for x in xs), high_rtt=len(bad),
                            residual_gt5=sum(abs(x['residual']) > 5000 for x in xs),
                            both=sum(abs(x['residual']) > 5000 for x in bad),
                            fc_publish_lag_us=stats(x['fc_pub_minus_t3'] for x in xs),
                            empty_500ppm=sum(x['pre_min_500ppm'] is None for x in xs)))
    save_csv(out/'historical_high_rtt.csv', high)
    return dict(logs=results, high=high, split={k: {key: sum(r[key] for r in results if r['hil'] == k)
                for key in ('n', 'high_rtt', 'residual_gt5', 'both', 'empty_500ppm')} for k in (0, 1)})


def main(src, out):
    out.mkdir()
    real = recorded(src, out)
    history = historical(src, out)
    save(out/'timing.json', dict(real=real, historical=history))
    print('K1 top RTT', real['worst']['rtt'], 'us. Historical contexts:', history['split'])


if __name__ == '__main__':
    main(*map(Path, sys.argv[1:]))
