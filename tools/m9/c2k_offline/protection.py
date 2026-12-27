"""Offline C2-J characterization. No alternative acceptance code is deployed.

The original file is read-only. Counterfactuals are labeled and reconstructed
only in a new private directory, never used in the real-window denominator.
"""
from collections import Counter
import csv
from hashlib import sha256
from itertools import zip_longest
import math
from pathlib import Path
import struct
import subprocess
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
from c2k_format import isolation, check, read_events, HEADER, TICK
from c2k_audit import schema, decode
from c2k_oracle import Oracle, Sync
from c2k_replay import vector, stats
from diagnose import save, save_csv
from scenarios import Scenario, cases, phase_cases


def digest(path):
    return sha256(path.read_bytes()).hexdigest()


def synthetic_payloads(src):
    p = src/'fixture/events.bin'
    check(digest(p) == 'd2df228f3a39758aa94137e02178121f2d369eabf513486b76f0c4f6140367dc',
          'wrong synthetic fixture')
    payloads = {}
    for e in read_events(p):
        if e.channel < 8:
            payloads.setdefault(e.channel, e.payload)
    # Healthy synthetic reference. The archived synthetic fixture had NaN yaw.
    data = bytearray(payloads[5])
    check(len(data) == 68 and math.isnan(struct.unpack_from('<f', data, 60)[0]), 'fixture yaw')
    struct.pack_into('<f', data, 60, 0.)
    payloads[5] = bytes(data)
    return payloads


def compare_window(raw):
    # No adjustments to any business payload or to either local clock.
    for name, drop, pulse in (
            ('recorded', (), None),
            ('omit28', (16924,), None),
            ('omit29', (16934,), None),
            ('omit28_29', (16924, 16934), None),
            ('field9999', (), 9999),
            ('field10000', (), 10000)):
        c = Scenario(name)
        for e in raw:
            if e.order in drop:
                continue
            if e.order == 16924 and pulse is not None:
                check(e.channel == 8 and len(e.payload) == 48 and
                      int.from_bytes(e.payload[-4:], 'little') == 10304, 'RTT location')
                e = e._replace(payload=e.payload[:-4]+struct.pack('<I', pulse))
            n = len(c.events)+1
            if e.channel == 8:
                c.tags[n] = 'original_order_'+str(e.order)
            c.events.append(e._replace(order=n))
        yield c


def dispatch(model, e, fields):
    i = e.channel
    w, t = e.wall//1000, e.mono
    reason, outcome = '', {}
    if i == TICK:
        mask, fault = model.tick(w, t)
        outcome.update(mask=mask, fault=fault, input_valid=int(fault == 0))
    if i <= 8:
        m = decode(fields[i], e.payload)
        if i == 8:
            reason = model.sync(Sync(w, t//1000, m.timestamp, m.remote_timestamp, m.observed_offset,
                                     m.estimated_offset, m.round_trip_time, m.source_protocol))
        else:
            finite = good = all(map(math.isfinite, vector(i, m)))
            counters = None
            if i == 0:
                good &= m.xy_valid and m.z_valid and m.v_xy_valid and m.v_z_valid
                counters = (m.xy_reset_counter, m.z_reset_counter, m.vxy_reset_counter, m.vz_reset_counter)
            if i == 1:
                good &= .81 <= sum(v*v for v in m.q) <= 1.21
                counters = (m.quat_reset_counter,)
            if i == 3:
                check(m.arming_state == 1 and not m.failsafe and m.nav_state != 14 and not m.hil_state,
                      'expected disarmed fixture')
            if i == 4:
                good &= m.thrust_setpoint_achieved and m.torque_setpoint_achieved and not (
                    m.motor_stop_mask or m.handled_motor_failure_mask or m.actuator_group_preflight_check_active)
            stamp = getattr(m, 'timestamp_sample', m.timestamp)
            reason = model.admit(i, m.timestamp, stamp, w, t, good, finite, counters)
            state = model.channels[i]
            outcome.update(accepted=int(reason in ('accepted', 'status_epoch')), high_water=state.stamp,
                           rejected=int(state.rejected), latched=int(state.latched))
    outcome.update(trusted=int(model.ready), channel=i, order=e.order)
    return outcome, reason


def evaluate(c, src, fields, binary, config, kind):
    directory = Path(c.name)
    if binary:
        directory.mkdir()
    path = directory/'events.bin'
    if kind == 'recorded':
        path = src/'gate/events.bin'
    else:
        stream = b''.join(HEADER.pack(*e[:-1])+e.payload for e in c.events)
        if binary:
            path.write_bytes(stream)
        else:
            check(stream == path.read_bytes(), ('reconstruction', c.name))
    if binary:
        with (directory/'driver.log').open('x') as log:
            subprocess.run([binary, path.resolve(), config], cwd=directory, stdout=log,
                           stderr=subprocess.STDOUT, check=True, timeout=25)
    if kind == 'recorded':
        check(digest(directory/'decisions.csv') == digest(src/'first/decisions.csv'), 'K2 regression')

    model, counts, tags, changes = Oracle(), Counter(), [], []
    initial = c.events[0].mono
    since, trusted_ns = None, 0
    with (directory/'decisions.csv').open() as f:
        for e, line in zip_longest(c.events, csv.DictReader(f)):
            check(e is not None and line is not None, 'different event counts')
            row = {k: int(v) for k, v in line.items()}
            before = model.ready
            expected, why = dispatch(model, e, fields)
            for match in (expected, c.expected.get(e.order, {})):
                for k, v in match.items():
                    check(v == row[k], (c.name, e.order, k, v, row[k], why))
            dt = e.mono-initial
            if before != model.ready:
                changes.append((dt, model.ready, why or 'clock'))
                if model.ready:
                    since = dt
                else:
                    trusted_ns += dt-since
            if e.channel < 8:
                counts['inputs'] += 1
                counts['accepted'] += row['accepted']
                counts['untrusted'] += int(why == 'untrusted')
                counts['pre_epoch'] += int(why == 'pre_epoch')
                counts['age'] += int(why == 'age')
                counts['duplicate'] += int(why == 'duplicate')
            if e.channel == TICK:
                counts['ticks'] += 1
                counts['valid'] += row['input_valid']
                counts['time_fault'] += int(bool(row['fault'] & 64))
                counts['after_28s_time_fault'] += int(dt >= 28000000000 and bool(row['fault'] & 64))
            if e.order in c.tags:
                tags.append(dict(case=c.name, tag=c.tags[e.order], dt_ns=dt, why=why, **row))
    duration = c.events[-1].mono-initial
    if model.ready:
        trusted_ns += duration-since
    return dict(case=c.name, scope=kind, sha256=digest(path), counts=counts,
                changes=changes, ready_end=model.ready, duration_ns=duration,
                trusted_ns=trusted_ns, specific_assertions=sum(map(len, c.expected.values()))), tags


def suite(src, binary):
    path = src/'gate/events.bin'
    check(digest(path) == 'c28027deb1cc67609a058268fb374fd2a4c0b99096181046ba74db270c4cf559',
          'K1 input integrity')
    cfg = HERE.parents[2]/'config/px4_v118_readonly.yaml'
    check(digest(cfg) == '2d381ccc2d8e4c16806836497b0fb7e678280d972c6b92d2dd7ba523ca40e4d1', 'config')
    topics = [l.split() for l in (src/'gate/meta.txt').read_text().splitlines() if l.startswith('topic ')]
    fields = [schema(src/'schema'/(t[3].split('/')[-1]+'.msg')) for t in topics[:9]]
    results, tags = {}, []
    for n, c in enumerate(compare_window(list(read_events(path)))):
        kind = 'recorded' if n == 0 else 'counterfactual'
        r, tagged = evaluate(c, src, fields, binary, cfg, kind)
        print(c.name, r['counts']['accepted'], r['counts']['time_fault'], r['changes'], flush=True)
        results[c.name] = r
        tags.extend(tagged)
    for c in cases(synthetic_payloads(src)):
        r, tagged = evaluate(c, src, fields, binary, cfg, 'synthetic')
        results[c.name] = r
        tags.extend(tagged)
    check(results['recorded']['counts']['accepted'] == 13529 and
          results['recorded']['counts']['time_fault'] == 151, 'replay')
    check(results['omit28']['counts']['accepted'] == 13529+503 and
          results['omit28']['counts']['time_fault'] == 101, 'missing spike effect')
    check(results['field9999']['changes'][-1][-1] == 'progress' and
          not results['field9999']['ready_end'], 'compressed follow-up')
    check(results['field10000']['changes'] == results['recorded']['changes'], 'strict RTT edge')
    synthetic = [v for v in results.values() if v['scope'] == 'synthetic']
    phase = []
    for c, r in phase_cases(list(read_events(path)), synthetic_payloads(src)):
        v, tagged = evaluate(c, src, fields, binary, cfg, 'phase')
        check(len(v['changes']) == 3 and v['changes'][1][2] == 'rtt', c.name)
        first, last = [x['dt_ns'] for x in tagged if x['tag'] in ('first_bad','healthy_again')]
        check(last-first == 1000*r['unavailable_tick_span_us'], c.name)
        with (Path(c.name)/'decisions.csv').open() as f:
            window = [line for e, line in zip(c.events, csv.DictReader(f), strict=True) if
                      e.channel == TICK and first <= e.mono-c.events[0].mono < last]
        check(len(window) == r['invalid_ticks'] and
              sum(bool(int(line['fault']) & 64) for line in window) == r['time_fault_ticks'] and
              not any(int(line['input_valid']) for line in window), c.name)
        results[c.name] = v
        tags.extend(tagged)
        phase.append(r)
    phase_stats = {period: {k: stats(x[k] for x in phase if x['period_us'] == period)
                            for k in ('invalid_ticks','time_fault_ticks','first_valid_after_trust_us',
                                      'unavailable_tick_span_us','pulse_to_first_valid_us')}
                   for period in (500000, 509000)}
    totals = dict(phase=phase_stats, synthetic=len(synthetic), checks=sum(v['specific_assertions'] for v in synthetic),
                  counts=sum((v['counts'] for v in synthetic), Counter()))
    print(totals)
    if binary:
        save_csv(Path('phase.csv'), phase)
        save_csv(Path('tagged.csv'), tags)
        save(Path('suite.json'), dict(totals=totals, results=results))
    return totals, results, tags, phase


if __name__ == '__main__':
    isolation()
    suite(Path(sys.argv[2]).resolve(), Path(sys.argv[1]).resolve())
