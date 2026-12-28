"""Offline TELEM2 measurements. No live transport and no flight admission decisions.

Read one pair of normalized analyzer and same-window C2-K replay exports.
Only direct line durations are reported unless clock and edge error budgets
are explicitly provided. Sample continuity and the bench guards must also be
verified independently of this parser.
"""
import argparse
import csv
import json
from pathlib import Path
import statistics
import sys

sys.path.insert(0, str(Path(__file__).resolve().parent))
import wire

check = wire.check
PPM = 1_000_000
SECTIONS = ('req_duration_ns', 'turn_ns', 'rep_duration_ns')
WINDOWS = {'check': 4, 'w1': 30, 'w2': 30, 'w3': 30}


def write_rows(path, rows):
    with path.open('x', newline='', encoding='utf-8') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]), lineterminator='\n')
        w.writeheader()
        w.writerows(rows)


def limits(span, ppm, error):
    """Conservative analyzer interval mapped to the FC clock, in ns."""
    return (max(0, (span-2*error)*PPM//(PPM+ppm)),
            wire.ceildiv((span+2*error)*PPM, PPM-ppm))


def bound(records, ppm, edge):
    if ppm is None and edge is None:
        for z in records:
            z['dominant'] = 'unresolved'
        return
    check(ppm is not None and edge is not None, 'specify both uncertainty bounds or neither')
    wire.constrain(records, ppm, edge)
    for z in records:
        # Compare a lower bound to half the largest possible flight time.
        # Origin is the full request stamp. Reception was truncated to us.
        duration_hi = z['t3_floor_ns']+999-z['t0_ns']
        parts = {'fc_before': z['fc_before_min_ns'], 'fc_after': z['fc_after_min_ns']}
        for key in SECTIONS:
            lo, hi = limits(z[key], ppm, edge)
            name = key[:-3]
            z[name+'_min_ns'] = lo
            z[name+'_max_ns'] = hi
            parts[name] = lo
        winners = [k for k, low in parts.items() if low*2 > duration_hi]
        check(len(winners) <= 1, 'inconsistent attribution')
        z['dominant'] = winners[0] if winners else 'unresolved'


def summarize(values):
    values = sorted(values)
    check(values, 'empty measurements')
    return dict(n=len(values), median=statistics.median(values),
                p99=values[(len(values)*99+99)//100-1], maximum=values[-1])


def stats(records):
    fields = ('rtt_us', *SECTIONS, 'on_wire_span_ns', 'residual_min_ns', 'residual_max_ns',
              'fc_before_min_ns', 'fc_before_max_ns', 'fc_after_min_ns', 'fc_after_max_ns')
    return {key: summarize([r[key] for r in records]) for key in fields if key in records[0]}


def annotate(rows):
    fast = [v for v in rows if v['rtt_us'] < 3000]
    for z in rows:
        rtt = z['rtt_us']
        z['group'] = 'fast' if rtt < 3000 else 'slow' if rtt >= 6000 else 'middle'
        z['rtt_limit_hit'] = int(rtt >= 10000)
        peer = None
        if rtt >= 6000 and fast:
            peer = min(fast, key=lambda f: (abs(z['t0_ns']-f['t0_ns']), f['t0_ns']))
        z['paired_fast_order'] = peer['order'] if peer else None
        z['paired_fast_dt_ns'] = peer['t0_ns']-z['t0_ns'] if peer else None


def analyze(uart, sync, out, label, ppm=None, edge=None):
    check(label in WINDOWS and not out.exists(), 'window name or existing output')
    sources = {'uart': uart, 'sync': sync}
    initial = {key: wire.fingerprint(p) for key, p in sources.items()}
    f, b = wire.parse_uart(uart)
    rows = wire.joined(sync, f, b)
    check(initial == {key: wire.fingerprint(p) for key, p in sources.items()}, 'inputs changed')
    check(all(0 < z['t3_floor_ns']+999-z['t0_ns'] and z['rtt_us'] > 0 for z in rows),
          'invalid flight time')
    annotate(rows)
    bound(rows, ppm, edge)
    first = min(z['t0_ns'] for z in rows)
    last = max(z['t0_ns'] for z in rows)
    def reversals(values):
        return sum(x['t0_ns'] > y['t0_ns'] for x, y in zip(values, values[1:]))

    meta = dict(label=label, planned_duration_s=WINDOWS[label],
                fc_origin_span_ns=last-first, window_coverage_verified=False,
                line_byte_span_ns={v.side:v.previous-v.first_begin for v in (f,b)},
                dds_origin_reversals=reversals(rows),
                reply_origin_reversals=reversals(sorted(rows,key=lambda z:z['rep_start_ns'])),
                clock_limits_supplied=ppm is not None,
                slow_without_fast=[z['order'] for z in rows
                                   if z['group']=='slow' and z['paired_fast_order'] is None],
                scope='file analysis only; capture coverage, hardware safety and clock specifications require separate evidence',
                hashes=initial, drift_bound_ppm=ppm, edge_bound_ns=edge, matched=len(rows),
                fast=sum(z['group']=='fast' for z in rows), slow=sum(z['group']=='slow' for z in rows),
                threshold_orders=[z['order'] for z in rows if z['rtt_limit_hit']],
                prior_coverage=sum(z['prior_8ms_ns'] is not None for z in rows),
                outside={v.side: dict(before=sum(k<first for k in v.frames), after=sum(k>last for k in v.frames))
                         for v in (f,b)},
                directions={v.side:dict(v.stats) for v in (f,b)}, stats=stats(rows))
    out.mkdir()
    write_rows(out/'exchanges.csv', rows)
    with (out/'summary.json').open('x', encoding='utf-8') as fd:
        json.dump(meta, fd, indent=2, allow_nan=False)
        fd.write('\n')
    return meta


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('label',choices=list(WINDOWS))
    p.add_argument('uart',type=Path)
    p.add_argument('sync',type=Path)
    p.add_argument('output',type=Path)
    p.add_argument('--ppm',type=int,help='relative drift ceiling vs FC in ppm (requires --edge-ns)')
    p.add_argument('--edge-ns',type=int,help='worst per-edge time error in ns (requires --ppm)')
    args=p.parse_args()
    print(json.dumps(analyze(args.uart,args.sync,args.output,args.label,args.ppm,args.edge_ns),indent=2))
