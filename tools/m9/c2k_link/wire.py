"""Passive dual-UART export audit. Reads CSV files only. No live interface.

One stable 0x81 XRCE serial session per input. Each byte occupies
[start_ns,end_ns) including start and stop, on one analyzer clock.
Use the separate replay-*/sync.csv generated from the same observation.
"""
from collections import Counter, deque
from dataclasses import dataclass
from pathlib import Path
import argparse
import csv
import hashlib
import json
import re
import struct
import sys

M9 = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(M9))
from c2k_audit import px4_exchange
from c2k_format import check
from c2k_oracle import Sync

SIDES = {'F2A': (1, 0), 'A2F': (0, 1)}
COLUMNS = ['direction', 'start_ns', 'end_ns', 'byte_hex', 'error']
TICK = struct.Struct('<iI')
BILLION = 1_000_000_000
MILLION = 1_000_000


def crc16(data):
    """Micro XRCE stream-framing CRC, initial 0, low byte first."""
    reg = 0
    for octet in data:
        reg ^= octet
        for _ in range(8):
            reg = (reg >> 1) ^ (0xA001 if reg & 1 else 0)
    return reg


def stamp(data, k):
    sec, nsec = TICK.unpack_from(data, k)
    check(sec >= 0 and nsec < BILLION, 'invalid XRCE time')
    return sec*BILLION+nsec


@dataclass(frozen=True)
class Frame:
    start: int
    end: int
    count: int
    origin: int
    receive: int
    transmit: int
    prior_8ms_ns: int | None
    preceding_gap_ns: int | None


class Direction:
    def __init__(self, side):
        self.side = side
        self.previous = None
        self.first_begin = None
        self.begin = None
        self.escape = False
        self.buffer = bytearray()
        self.recent = deque()
        self.frames = {}
        self.stats = Counter()

    def feed(self, a, b, v):
        check(self.previous is None or a >= self.previous, 'overlap or disorder on '+self.side)
        check(10000 <= b-a <= 11700, 'expected 921600 8N1, full byte times in ns')
        self.stats['bytes'] += 1
        if v == 0x7e:
            check(self.begin is None, 'interrupted XRCE frame')
            self.begin = a
            if self.first_begin is None:
                self.first_begin = a
            self.gap = None if self.previous is None else a-self.previous
            self.count = 0
        self.previous = b
        if self.begin is None:
            check(not self.stats['frames'], 'extra bytes between XRCE frames')
            self.stats['leading_partial_bytes'] += 1
            return
        self.count += 1
        if self.side == 'F2A':
            self.recent.append((a, b))
            # Keep the entire pre-frame interval even when serial delivery
            # stalls partway through a frame.
            if v == 0x7e:
                while self.recent and self.recent[0][1] <= a-8000000:
                    self.recent.popleft()
        if v == 0x7e:
            return
        if self.escape:
            check(v in (0x5d, 0x5e), 'bad escape')
            self.escape = False
            v ^= 0x20
        elif v == 0x7d:
            self.escape = True
            return
        self.buffer.append(v)
        if len(self.buffer) < 4:
            return
        length = self.buffer[2]+256*self.buffer[3]
        check(4 <= length <= 4096, 'unexpected length')
        if len(self.buffer) != length+6:
            return
        check(tuple(self.buffer[:2]) == SIDES[self.side], 'physical direction or address mismatch')
        data = self.buffer[4:-2]
        check(crc16(data) == int.from_bytes(self.buffer[-2:], 'little'), 'bad XRCE CRC')
        self.stats['frames'] += 1
        check(data[0] == 0x81, 'unexpected session ID')
        if len(data) >= 8 and data[4] in (14, 15):
            query = data[4] == 14
            check(query == (self.side == 'F2A') and data[1] == 0 and data[5] == 1,
                  'unsupported timestamp format')
            size = 8 if query else 24
            check(len(data) == 8+size and int.from_bytes(data[6:8], 'little') == size,
                  'unexpected timestamp length')
            origin = stamp(data, 8 if query else 24)
            sent, received = (0, 0) if query else (stamp(data, 8), stamp(data, 16))
            check(sent >= received, 'agent clock or field order')
            check(origin not in self.frames, 'duplicate timestamp origin')
            busy = sum(max(0, end-max(start, self.begin-8000000)) for start, end in
                       self.recent if end <= self.begin)
            if self.side != 'F2A' or self.begin-self.first_begin < 8000000:
                busy = None
            self.frames[origin] = Frame(self.begin, b, self.count, origin, received, sent, busy, self.gap)
            self.stats['timestamps'] += 1
        self.begin = None
        self.buffer.clear()

    def finish(self):
        if self.begin is not None:
            self.stats['trailing_partial_bytes'] = self.count
        check(self.stats['timestamps'] > 0, 'missing timestamp direction')


def parse_uart(path):
    sides = {s: Direction(s) for s in SIDES}
    with path.open(newline='', encoding='utf-8-sig') as stream:
        reader = csv.reader(stream)
        check(next(reader, None) == COLUMNS, 'UART header')
        for n, line in enumerate(reader, 2):
            try:
                side, a, b, byte, err = line
                check(side in SIDES and err == '0' and re.fullmatch('[0-9a-fA-F]{2}', byte),
                      'direction, byte or UART error')
                sides[side].feed(int(a), int(b), int(byte, 16))
            except (ValueError, KeyError) as exc:
                raise ValueError(f'UART row {n}: {exc}') from exc
    for d in sides.values():
        d.finish()
    return sides['F2A'], sides['A2F']


def joined(sync, forward, back):
    """Full origin nanoseconds on the wire. Match to the FC microsecond bin + remote."""
    bins = {}
    for origin, packet in forward.frames.items():
        bins.setdefault(origin//1000, []).append(packet)
    results = []
    used = set()
    with sync.open(newline='', encoding='utf-8-sig') as f:
        data = csv.DictReader(f)
        for row in data:
            x = Sync(int(row['wall_ns'])//1000, int(row['mono_ns']), int(row['stamp']),
                     int(row['remote']), int(row['observed']), int(row['estimated']),
                     int(row['rtt']), int(row['protocol']))
            t0, t3 = px4_exchange(x)
            check(t0 in bins and len(bins[t0]) == 1, 'no unique request at '+str(t0))
            q = bins[t0][0]
            check(q.origin in back.frames, 'missing reply at '+str(t0))
            reply = back.frames[q.origin]
            check(q.end <= reply.start and reply.transmit//1000 == x.remote, 'reply timing or stamp')
            check(q.origin not in used, 'duplicate DDS request')
            used.add(q.origin)
            check(not results or int(row['order']) > results[-1]['order'], 'DDS event order')
            results.append(dict(order=int(row['order']), t0_ns=q.origin, t3_floor_ns=t3*1000,
                 rtt_us=x.rtt, agent_tx_ns=reply.transmit, agent_receive_field_ns=reply.receive,
                 req_start_ns=q.start, req_end_ns=q.end, rep_start_ns=reply.start, rep_end_ns=reply.end,
                 req_n=q.count, rep_n=reply.count, prior_8ms_ns=q.prior_8ms_ns,
                 prior_gap_ns=q.preceding_gap_ns, req_duration_ns=q.end-q.start,
                 turn_ns=reply.start-q.end, rep_duration_ns=reply.end-reply.start,
                 on_wire_span_ns=reply.end-q.start))
    check(len(results) >= 2, 'insufficient exchanges')
    # Keep the DDS order for diagnosis. The response to an earlier
    # request can be delivered after the response to a newer one.
    ordered = sorted(results, key=lambda z: z['t0_ns'])
    check(all(a['req_end_ns'] <= b['req_start_ns'] for a, b in zip(ordered,ordered[1:])),
          'request timestamp order conflicts with wire order')
    first, last = min(used), max(used)
    for src in (forward, back):
        keys = {t for t in src.frames if first <= t <= last}
        check(keys == used, 'unmatched interior timestamp')
    return results


def ceildiv(a, b):
    return -((-a)//b)


def constrain(records, ppm=500, edge_ns=500):
    """Conditional bounds. No cross-machine equality of clock epochs is assumed.

    At request start A-F <= req_start - t0. At reply end
    A-F >= rep_end - t3. Expand by maximum relative drift and endpoint
    uncertainty. Distinct offsets are allowed at either end. The combined
    residual has a more precise, within-exchange constraint.
    """
    check(0 <= ppm < MILLION and 0 <= edge_ns <= 1000000, 'invalid uncertainty')
    for z in records:
        start, finish = z['t0_ns'], z['t3_floor_ns']
        check(0 < finish-start < 10*BILLION, 'invalid exchange')
        lows, highs = [], []
        for y in records:
            if abs(y['t0_ns']-start) > 2100000000:
                continue
            delta = max(abs(finish+999-y['t0_ns']), abs(start-y['t3_floor_ns']-999))
            pad = edge_ns+ceildiv(ppm*delta, MILLION)
            lows.append(y['rep_end_ns']-y['t3_floor_ns']-999-pad)
            highs.append(y['req_start_ns']-y['t0_ns']+pad)
        lo, hi = max(lows), min(highs)
        check(lo <= hi, 'clock/association bounds inconsistent')
        wire = z['on_wire_span_ns']
        total_lo = max(0, finish-start-ceildiv((wire+2*edge_ns)*MILLION, MILLION-ppm))
        total_hi = finish+999-start-(wire-2*edge_ns)*MILLION//(MILLION+ppm)
        q = z['req_start_ns']-start
        r = finish-z['rep_end_ns']
        pre_lo = max(0, q-hi-edge_ns)
        pre_hi = q-lo+edge_ns
        post_lo = max(0, r+lo-edge_ns)
        post_hi = r+hi+999+edge_ns
        check(pre_lo <= pre_hi and post_lo <= post_hi and
              max(pre_lo+post_lo, total_lo) <= min(pre_hi+post_hi, total_hi),
              'negative or incompatible residual')
        z.update(residual_min_ns=total_lo, residual_max_ns=total_hi,
                 fc_before_min_ns=max(pre_lo, total_lo-post_hi),
                 fc_before_max_ns=min(pre_hi, total_hi-post_lo),
                 fc_after_min_ns=max(post_lo, total_lo-pre_hi),
                 fc_after_max_ns=min(post_hi, total_hi-pre_lo))
    return records


def fingerprint(path):
    h = hashlib.sha256()
    with path.open('rb') as f:
        for block in iter(lambda: f.read(1024*1024), b''):
            h.update(block)
    return h.hexdigest()


def analyze(uart, sync, out, ppm, edge_ns):
    before = {k:fingerprint(p) for k,p in (('uart',uart),('sync',sync))}
    forward, back = parse_uart(uart)
    vals = constrain(joined(sync, forward, back), ppm, edge_ns)
    check(before == {'uart':fingerprint(uart), 'sync':fingerprint(sync)}, 'inputs changed')
    def inversions(rows):
        return sum(a['t0_ns'] > b['t0_ns'] for a,b in zip(rows,rows[1:]))
    meta = dict(sha256=before, ppm=ppm, edge_ns=edge_ns, exchanges=len(vals),
                dds_origin_reversals=inversions(vals),
                reply_origin_reversals=inversions(sorted(vals, key=lambda x:x['rep_start_ns'])),
                prior_8ms_covered=sum(x['prior_8ms_ns'] is not None for x in vals),
                directions={d.side:dict(d.stats, unmatched_outside=len(d.frames)-len(vals))
                            for d in (forward,back)})
    out.mkdir()
    with (out/'wire_pairs.csv').open('x', newline='') as f:
        w = csv.DictWriter(f, fieldnames=vals[0].keys(), lineterminator='\n')
        w.writeheader()
        w.writerows(vals)
    (out/'quality.json').write_text(json.dumps(meta, indent=2)+'\n')
    return meta


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('uart', type=Path)
    ap.add_argument('sync', type=Path)
    ap.add_argument('out', type=Path)
    ap.add_argument('--ppm', type=int, default=500)
    ap.add_argument('--edge-ns', type=int, default=500)
    args = ap.parse_args()
    print(analyze(args.uart, args.sync, args.out, args.ppm, args.edge_ns))

