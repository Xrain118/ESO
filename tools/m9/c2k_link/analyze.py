"""Audit serial-path observations using only archived bytes. Python 3.10+.

No hardware, ROS or network APIs. All board clock arithmetic uses integers.
Intervals in the exported trace refer to scheduler records, not packet capture.
"""
from bisect import bisect_left, bisect_right
from collections import Counter
import json
from pathlib import Path
import re
import statistics
import struct
import sys

M9 = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(M9), str(M9/'c2k_offline')]
from c2k_audit import decode, schema, audit, load
from c2k_format import check, read_events
from c2k_replay import stats
from diagnose import DRIFTS, exchange, with_bounds, save, save_csv

LABELS = ('a1', 'b1', 'b2', 'a2', 'b3')
TASKS = (1079, 1080, 1081)
SW = struct.Struct('<IHHIIQII')
SAMPLE = struct.Struct('<22Q')
MARGIN = 2500  # ns: +/-2 us mapping sensitivity plus half a microsecond for remote
TX_WINDOW = 500000
TARGETS = [('a1', 5), ('a1', 6), ('b2', 18), ('b3', 30), ('b1', 4), ('b3', 6)]


def lines(file):
    return [json.loads(line) for line in file.read_text().splitlines()]


class Runs:
    """Pair per-thread records, discarding only incomplete intervals at the edges."""

    def __init__(self, rows):
        check(len(rows) >= 2 and all(a[0] < b[0] and a[1] != b[1]
                                    for a, b in zip(rows, rows[1:])), 'switch order or alternation')
        self.nraw = len(rows)
        self.leading = int(rows[0][1])
        self.trailing = int(not rows[-1][1])
        rows = rows[self.leading:len(rows)-self.trailing]
        self.spans = []
        for a, b in zip(rows[::2], rows[1::2], strict=True):
            check(a[2] == b[2] and not a[1] and b[1], 'CPU changes during on-CPU interval')
            self.spans.append((a[0], b[0], b[2], b[3]))
        self.start = [a for a, *_ in self.spans]
        self.end = [b for _, b, *_ in self.spans]

    def inside(self, t, tol=0):
        i = bisect_right(self.start, t)-1
        return i if i >= 0 and self.start[i]+tol <= t < self.end[i]-tol else None

    def hits(self, a, b):
        return self.start[bisect_left(self.start, a):bisect_left(self.start, b)]

    def overlap(self, a, b):
        return self.spans[bisect_left(self.end, a):bisect_right(self.start, b)]


def switches(path):
    tasks = {k: [] for k in TASKS}
    for kind, flags, size, pid, tid, t, cpu, _ in SW.iter_unpack(path.read_bytes()):
        check(kind == 14 and size == SW.size and flags in (0, 8192, 24576) and
              pid == 1048 and tid in TASKS and cpu < 8, 'switch metadata')
        tasks[tid].append((t, bool(flags & 8192), cpu, int(bool(flags & 16384))))
    return [Runs(tasks[tid]) for tid in TASKS]


class Meter:
    # Indices of data, start and end of each read in the 22Q counter record.
    INDEX = {'irq': (3, 2, 4), 'rx': (5, 4, 7), 'tx': (8, 7, 10),
             'reads': (6, 4, 7), 'writes': (9, 7, 10)}

    def __init__(self, path, detail):
        self.rows = list(SAMPLE.iter_unpack(path.read_bytes()))
        self.detail = detail
        self.t = [x[0] for x in self.rows]
        check(len(self.t) >= 5000 and all(x[20] < y[0] for x, y in zip(self.rows, self.rows[1:])),
              'sampler order')
        check(all(x[0] <= x[2] <= x[20] and x[21] in (0, 1) for x in self.rows), 'clock pair')
        clean = [x[1]-(x[0]+x[2])//2 for x in self.rows if x[2]-x[0] <= 500]
        self.offset = statistics.median_low(clean)
        self.offset_span = max(clean)-min(clean)
        self.usable = len(clean)
        check(self.offset_span <= 500 and len(clean) > .9*len(self.t), 'board clock relation')
        self.tables = {}
        if detail:
            check(all(x[2] <= x[4] <= x[7] <= x[10] <= x[20] for x in self.rows), 'read bracket')
            for k, (idx, begin, end) in self.INDEX.items():
                vals = [x[idx] for x in self.rows]
                check(vals[0] < vals[-1] and all(x <= y for x, y in zip(vals, vals[1:])), 'counter '+k)
                self.tables[k] = ([x[begin] for x in self.rows], [x[end] for x in self.rows], vals)
        else:
            check(all(not any(x[3:20]) and not x[21] for x in self.rows), 'unexpected A counters')

    def change(self, key, a, b, uncertainty=0):
        """Guaranteed and possible change using entire read brackets. No interpolation."""
        if not self.detail:
            return None, None
        start, end, vals = self.tables[key]
        check(a <= b and end[0] < a-uncertainty and b+uncertainty < start[-1], 'coverage '+key)
        def floor(t):
            return vals[bisect_right(end, t)-1]
        def ceil(t):
            return vals[bisect_left(start, t)]
        return max(0, floor(b-uncertainty)-ceil(a+uncertainty)), ceil(b+uncertainty)-floor(a-uncertainty)

    def match_write(self, tx, bout, t):
        if not self.detail:
            return {}
        a, b, *_ = bout
        # Demand a unique increment, a single write and a single overlapping sender run.
        step = [(p, q) for p, q in zip(self.rows, self.rows[1:])
                if p[8] != q[8] and p[7] <= b and q[10] >= a]
        check(len(step) == 1, 'write count')
        p, q = step[0]
        check(q[9]-p[9] == 1 and 39 <= q[8]-p[8] <= 43 and tx.overlap(p[7], q[10]) == [bout],
              'write attribution')
        return dict(tx_bytes=q[8]-p[8], tx_step_lo_ns=p[7]-t, tx_step_hi_ns=q[10]-t)

    def summary(self):
        p = self.rows
        fine = [b[0]-a[0] for a, b in zip(p, p[1:]) if a[21] and b[21]]
        duration = (self.t[-1]-self.t[0])/1e9
        return dict(samples=len(p), clean_pairs=self.usable, offset_ns=self.offset,
                    clean_offset_range_ns=self.offset_span, fast=sum(x[21] for x in p),
                    fast_spacing_ns=stats(fine), spacing_ns=stats(b-a for a, b in zip(self.t, self.t[1:])),
                    sampler_span_s=duration,
                    counter_delta={k: c[-1]-c[0] for k, (_, _, c) in self.tables.items()},
                    rx_Bps=round((p[-1][5]-p[0][5])/duration, 3) if self.detail else None)


def observer(root, label, meter, tasks, events):
    entries = lines(root/label/'board.jsonl')
    rv, = [x for x in entries if x[2] == 'observer_ret']
    check(rv[3] == 0 and rv[4].startswith('observer '+label+' '), 'observer exit')
    fields = dict(re.findall(r'(\w+)=([\d,]+)', rv[4]))
    start, end, cpu = map(int, (fields['start'], fields['end'], fields['cpu_ns']))
    meta = meter.summary()
    check(start <= meter.t[0] < events[0].mono < events[-1].mono < meter.t[-1] <= end,
          'incomplete coverage')
    check([int(x) for x in fields['switches'].split(',')] == [k.nraw for k in tasks], 'switch count')
    check(int(fields['samples']) == meta['samples'] and int(fields['fine']) == meta['fast'], 'n samples')
    monitor = 'linkmon2' if label in ('b2', 'b3') else 'linkmon'
    bininfo = load(root/('monbuild2.json' if monitor == 'linkmon2' else 'monbuild.json'))
    hashes = [x[3] for x in entries if x[2] == 'hashes']
    check(len(hashes) == 2 and hashes[0] == hashes[1] and hashes[0][monitor] == bininfo['digest']
          and hashes[0]['../m9-c2-k-20261224-1955/c2k_record'] == load(root/'armbuild.json')['digest'],
          'board binary')
    meta.update(process_cpu_pct=100*cpu/(end-start), duration_ns=end-start, switches=fields['switches'],
                incomplete_ends=[[r.leading, r.trailing] for r in tasks])
    return meta


def at(t, r):
    return (t-r)/1000


def describe_one(root, label, widths):
    folder = root/label
    rec = list(read_events(folder/'events.bin'))
    raw = audit(root, label)
    check(json.loads(json.dumps(raw)) == load(root/'checks'/('audit-'+label+'.json')), 'K2 re-audit')
    sm = load(root/('replay-'+label)/'summary.json')
    check(not sm['sequences']['errors'] and sm['sequences']['rmw_reported_lost'] == 0 and
          not sm['audit']['mismatches'] and not sm['audit']['false_accept'] and
          not sm['audit']['false_reject'], 'lost samples or K2 discrepancy')
    board = raw['board']
    check(board['journal_same'] and not board['journal_lines_delta'] and board['restarts'] == [0, 0],
          'board service changes')
    check(sm['actual_c2i']['masks'] == {'206': 1500} and sm['actual_c2i']['faults'] == {'34': 1500},
          'bench faults changed')
    rx, tx, proc = tasks = switches(folder/'switch.bin')
    meter = Meter(folder/'counters.bin', label.startswith('b'))
    info = observer(root, label, meter, tasks, rec)
    delta = meter.offset
    dds = [e for e in rec if e.channel <= 8]
    check(all(e.source > 0 and e.source <= e.wall for e in dds), 'RMW source stamp')
    check(all(proc.inside(e.source-delta, MARGIN) is not None for e in dds), 'DDS vs processing')
    other = [e for e in dds if e.channel < 8]
    check(all(0 <= e.length-4-widths[e.channel] <= 3 for e in other), 'serialized widths')
    sync = [e for e in dds if e.channel == 8]
    types = schema(root/'schema/TimesyncStatus.msg')
    points = []
    for n, e in enumerate(sync, 1):
        m = decode(types, e.payload)
        z = exchange(m.timestamp, m.remote_timestamp, m.observed_offset, m.estimated_offset,
                     m.round_trip_time, m.source_protocol)
        z.update(window=label, n=n, order=e.order, seq=e.publication, tick_s=(e.mono-rec[0].mono)/1e9,
                 stamp=m.timestamp, pub_after_t3_us=m.timestamp+z['estimated']-z['t3'],
                 r_ns=m.remote_timestamp*1000+500-delta,
                 remote_to_dds_us=(e.source-m.remote_timestamp*1000)/1000,
                 dds_to_probe_us=(e.wall-e.source)/1000, rmw_to_probe_us=(e.wall-e.received)/1000)
        check(z['pub_after_t3_us'] >= 0, 'FC publication time')
        points.append(z)
    with_bounds(points)
    negative = {}
    for shift in (-3000, -1500, 1500, 3000):
        negative[shift] = sum(proc.inside(z['r_ns']+shift*1000) is not None for z in points)
    near, timeline = [], []
    prior_tx = set()
    for z in points:
        t = z['r_ns']
        check(meter.t[0] < t-13000000 and t+1000000 < meter.t[-1], 'observation span')
        pi = proc.inside(t, MARGIN)
        check(pi is not None and pi > 0, 'timestamp outside handler')
        ps, pe, pc, preempt = proc.spans[pi]
        prev = proc.end[pi-1]
        send = tx.overlap(t-MARGIN, t+TX_WINDOW+MARGIN)
        check(len(send) == 1 and send[0][0] > t+MARGIN and send[0][1] < t+TX_WINDOW-MARGIN,
              'ambiguous dispatch')
        ts, te, tc, _ = send[0]
        check(ts not in prior_tx, 'duplicate attribution')
        prior_tx.add(ts)
        inv = rx.hits(prev, ps)
        close = rx.start[bisect_right(rx.start, t)-1]
        z.update(process_start_us=at(ps, t), process_end_us=at(pe, t), process_cpu=pc,
                 process_preempt=preempt, prev_process_end_us=at(prev, t),
                 prev_preempt=proc.spans[pi-1][3], process_gap_us=at(ps, prev),
                 rx_in_gap=len(inv), first_in_gap_us=at(inv[0], t) if inv else None,
                 last_in_gap_us=at(inv[-1], t) if inv else None,
                 max_spacing_in_gap_us=max((at(b, a) for a, b in zip(inv, inv[1:])), default=None),
                 latest_rx_start_us=at(close, t), tx_start_us=at(ts, t), tx_end_us=at(te, t), tx_cpu=tc,
                 tx_bytes=None, tx_step_lo_ns=None, tx_step_hi_ns=None)
        z.update(meter.match_write(tx, send[0], t))
        z['fine_at_stamp'] = meter.rows[bisect_right(meter.t, t)-1][-1]
        for ppm in DRIFTS:
            high = z[f'pre_max_{ppm}ppm']
            z[f'post_min_{ppm}ppm'] = z['rtt']-high if high is not None else None
        lower = z['pre_min_500ppm']
        check(lower is not None, 'empty 500ppm intersection')
        for key in ['rx', 'reads', 'irq']:
            for name, a, b, error in [('gap', prev, ps, 0), ('gap_to_stamp', prev, t, MARGIN),
                                      ('6ms', t-6000000, t, MARGIN),
                                      ('within_pre', t-lower*1000, t, 15000)]:
                little, much = meter.change(key, a, b, error)
                z[key+'_'+name+'_min'] = little
                z[key+'_'+name+'_max'] = much
        for width in [2, 4, 6, 8]:
            z['rx_runs_'+str(width)+'ms'] = len(rx.hits(t-width*1000000, t))
        batch = sorted((x for x in other if 0 <= z['remote']*1000-x.source <= 2000000),
                       key=lambda x: x.source)
        for width in (500, 1000, 2000):
            z['payload_'+str(width)+'us'] = sum(widths[e.channel] for e in batch
                                                if z['remote']*1000-e.source <= width*1000)
        for e in batch:
            near.append(dict(window=label, n=z['n'], order=e.order, channel=e.channel,
                             payload=widths[e.channel], delta_ns=e.source-z['remote']*1000))
        if (label, z['n']) in TARGETS:
            for task, series in zip(['rx', 'tx', 'process'], tasks):
                for a, b, cpu, pre in series.overlap(t-12000000, t+2000000):
                    timeline.append(dict(window=label, n=z['n'], thread=task,
                                         enter_ns=a-t, leave_ns=b-t, cpu=cpu, preempt=pre))
    check(all(x['t0'] < y['t0'] for x, y in zip(points, points[1:])), 'origin order')
    info.update(shift_controls=negative, dds_in_processing=len(dds),
                callback_residual_ns=stats(e.wall-e.mono-delta for e in rec),
                clock_guard_matches=len(points), write_mapped=sum(bool(x['tx_bytes']) for x in points))
    return points, near, timeline, info, raw, sm


def overview(points):
    def field(key):
        return stats(z[key] for z in points if z[key] is not None)
    return dict(exchanges=len(points), rtt_us=field('rtt'), over=sum(z['rtt'] >= 10000 for z in points),
                intervals_below_100ms=sum(0 < (z['origin_spacing'] or 0) < 100000 for z in points),
                negative_waits=sum((z['wait_after_reply'] or 0) < 0 for z in points),
                publish_minus_process_us=field('pub_after_t3_us'), process_entry_us=field('process_start_us'),
                tx_start_us=field('tx_start_us'), tx_end_us=field('tx_end_us'),
                rx_runs=field('rx_runs_6ms'), dds_delay_us=field('dds_to_probe_us'),
                rx_bytes_lower=field('rx_6ms_min'), rx_bytes_upper=field('rx_6ms_max'),
                gap_us=field('process_gap_us'), payload=field('payload_1000us'),
                pre_over_half={ppm: sum(x[f'pre_min_{ppm}ppm'] is not None and
                                        x[f'pre_min_{ppm}ppm']*2 > x['rtt'] for x in points)
                               for ppm in DRIFTS})


def groups(points):
    result = {'all': overview(points)}
    for tag, subset in [('under3000', [x for x in points if x['rtt'] < 3000]),
                        ('middle', [x for x in points if 3000 <= x['rtt'] < 6000]),
                        ('atleast6000', [x for x in points if x['rtt'] >= 6000]),
                        ('atleast8000', [x for x in points if x['rtt'] >= 8000]),
                        ('meter', [x for x in points if x['fine_at_stamp']])]:
        result[tag] = overview(subset)
    result['workload'] = {}
    for interval in (500, 1000, 2000):
        k = f'payload_{interval}us'
        result['workload'][interval] = {g:stats(x['rtt'] for x in points if l <= x[k] < h)
                                         for g, l, h in [('zero', 0, 1), ('light', 1, 300),
                                                        ('heavy', 300, 100000)]}
    return result


def main(root, out):
    out.mkdir()
    widths = [x['payload_bytes'] for x in load(root/'inputs/wire.json')['inputs'].values()]
    check(widths == [216, 49, 40, 83, 61, 64, 28, 28], 'writer sizes')
    windows, allrows, payloads, runs = {}, [], [], []
    stats_by_window = []
    for label in LABELS:
        points, near, span, info, audit_data, sm = describe_one(root, label, widths)
        allrows.extend(points)
        payloads.extend(near)
        runs.extend(span)
        board, host = audit_data['board'], audit_data['flight']
        rt = overview(points)
        windows[label] = dict(meter=info, timing=rt, issues=sm['issues'], audit=sm['audit'],
                              first_trusted_s=sm['sync']['first_trusted_s'],
                              changes=audit_data['transitions'], board=board, flight=host)
        stats_by_window.append(dict(window=label, n=rt['exchanges'], median=rt['rtt_us']['median'],
              max=rt['rtt_us']['max'], over=rt['over'], rows=sm['rows'],
              inputs=info['dds_in_processing']-len(points), status=sum(
                  sm['actual_c2i']['faults'].values()), vehicle=sm['streams']['vehicle_status_v4']['total'],
              held_start=audit_data['startup_rejects'], held_later=audit_data['loss_rejects'],
              accepted=audit_data['accepted'], heartbeat=host['heartbeats'],
              disarmed=host['actuator_checks'], px4_status=host['commander_checks'],
              xrce=host['xrce_checks'], snapshots=host['uorb_snapshots'],
              payload_tx_min=host['tx_bps']['min'], payload_tx_max=host['tx_bps']['max'],
              exact=len(host['uorb_exact_matches']), checks=board['checks'],
              graphs=len((root/label/'graph.txt').read_text().splitlines()),
              cuts=info['fast'], triggered=sum(z['fine_at_stamp'] for z in points),
              rx_Bps=info['rx_Bps'], proc_cpu_pct=round(info['process_cpu_pct'],3),
              system_busy_pct=round(board['all_cpu_busy_pct'],3)))
    save_csv(out/'windows.csv', stats_by_window)
    save_csv(out/'exchanges.csv', allrows)
    save_csv(out/'prior_writes.csv', payloads)
    save_csv(out/'run_intervals.csv', runs)
    save_csv(out/'tx_deltas.csv', [dict(window=z['window'], n=z['n'], order=z['order'],
             tx_start_us=z['tx_start_us'], tx_end_us=z['tx_end_us'], tx_bytes=z['tx_bytes'],
             tx_step_lo_ns=z['tx_step_lo_ns'], tx_step_hi_ns=z['tx_step_hi_ns'])
             for z in allrows if z['tx_bytes'] is not None])
    answer = dict(windows=windows, scheduled=groups([z for z in allrows if z['window']!='b3']),
                  complete=groups(allrows), fine=groups([z for z in allrows if z['fine_at_stamp']]),
                  totals={key: sum(w[key] for w in stats_by_window) for key in
                          ('n','over','rows','inputs','status','vehicle','held_start','held_later',
                           'accepted','heartbeat','disarmed','px4_status','xrce','snapshots','exact',
                           'checks','graphs','cuts','triggered')},
                  tx_sizes=dict(Counter(z['tx_bytes'] for z in allrows if z['tx_bytes'] is not None)),
                  negative_controls={k:sum(w['meter']['shift_controls'][k] for w in windows.values())
                                     for k in (-3000,-1500,1500,3000)})
    save(out/'summary.json', answer)
    print('Verified',answer['totals'])
    return answer


if __name__ == '__main__':
    if len(sys.argv)!=3:
        raise SystemExit('analyze.py BUNDLE NEW_OUTPUT_DIRECTORY')
    main(*[Path(p).resolve() for p in sys.argv[1:]])
