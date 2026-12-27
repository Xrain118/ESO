#!/usr/bin/env python3
"""Offline verification of a K1 bench archive. Python standard library, no ROS or ports.

Read the exact stored CDR1 data using the embedded v1.18 .msg files. Verify time
and sequence decisions against the replay trace. Check the separate flight, graph,
service and host records without comparing clocks across computers.
"""
from collections import Counter, defaultdict
import csv
from datetime import datetime
import hashlib
from itertools import zip_longest
import json
import math
from pathlib import Path
import re
import struct
import sys
from types import SimpleNamespace

from c2k_format import START, END, TICK, UNSUPPORTED, check, read_events
from c2k_oracle import LIMIT, Sync, Oracle
from c2k_replay import stats, vector, echoes, inspect_graph

FORMAT = dict(uint8='B', int8='b', bool='?', uint16='H', uint32='I', uint64='Q', int64='q',
              float32='f', float64='d', string='I')
STAMPS = ('local_position_timestamp_sample', 'attitude_timestamp_sample',
          'angular_velocity_timestamp_sample', 'vehicle_status_timestamp', 'allocator_timestamp',
          'reference_timestamp', 'native_thrust_timestamp_sample', 'native_torque_timestamp_sample')


def load(path):
    return json.loads(path.read_bytes())


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def schema(file):
    fields = []
    for line in file.read_text().splitlines():
        declaration = line.partition('#')[0].strip()
        if not declaration or '=' in declaration:
            continue
        typename, field = declaration.split()
        kind, _, array = typename.partition('[')
        fmt = FORMAT[kind]
        size = struct.calcsize('<'+fmt)
        fields.append((field, kind, size, struct.Struct('<'+array.rstrip(']')+fmt)))
    return fields


def decode(fields, payload):
    check(payload[:2] == b'\x00\x01', 'expected little-endian CDR1')
    raw = memoryview(payload)[4:]
    result = {}
    p = 0
    for key, kind, size, parser in fields:
        p += -p % size
        values = parser.unpack_from(raw, p)
        p += parser.size
        if kind == 'string':
            length = values[0]
            check(0 < length <= len(raw)-p and raw[p+length-1] == 0, 'CDR string')
            result[key] = bytes(raw[p:p+length-1]).decode()
            p += length
        else:
            result[key] = values[0] if len(values) == 1 else values
    check(0 <= len(raw)-p <= 3, (len(raw), p))
    return SimpleNamespace(**result)


def named(rows, field):
    return [r for r in rows if r[2] == field]


def px4_exchange(x):
    """Infer client times (us) for diagnostics, never inputs to the gate.

    Timesync.cpp truncates the negative half-sum toward zero. For odd
    round trips this makes the implicit midpoint round up by 0.5 us.
    The archived session.c callback supplies the Agent transmit stamp.
    """
    check(x.observed < 0 and x.rtt >= 0 and x.protocol == 2, 'non-DDS or unexpected offset')
    processed = x.remote + x.observed + x.rtt//2
    origin = processed-x.rtt
    check(origin > 0 and -((2*x.remote-origin-processed)//2) == x.observed, 'offset inverse')
    return origin, processed


def exchange_report(synced):
    result = []
    for e, m in synced.values():
        x = Sync(e.wall//1000, e.mono//1000, m.timestamp, m.remote_timestamp, m.observed_offset,
                 m.estimated_offset, m.round_trip_time, m.source_protocol)
        if x.protocol != 2 or x.observed >= 0:
            continue
        origin, processed = px4_exchange(x)
        previous = result[-1] if result else None
        result.append(dict(order=e.order, origin_us=origin, processed_us=processed,
                           rtt_us=x.rtt, publish_minus_processed_us=x.stamp+x.estimate-processed,
                           origin_spacing_us=origin-previous['origin_us'] if previous else None,
                           start_after_previous_us=origin-previous['processed_us'] if previous else None))
    return result


def system_data(rows, start, end):
    samples = named(rows, 'sample')
    check(samples[0][0] <= start < end <= samples[-1][0], 'resource coverage')
    check([r[3] for r in named(rows, 'ret')] == [0] and not named(rows, 'error'), 'probe return')
    hashes = named(rows, 'hashes')
    check(len(hashes) == 2 and hashes[0][3:] == hashes[1][3:], 'board binary, service or boot changed')
    journal = named(rows, 'journal')
    check(len(journal) == 2, 'journal coverage')
    check('NRestarts' in samples[-1][3][1], 'ESO service metadata')
    ids = [samples[0][4][0], samples[0][6][0], str(named(rows, 'launched')[0][3])]
    for r in samples:
        check(r[3:7] == samples[0][3:7] and r[4] == r[5] == [ids[0]] and
              r[6] == [ids[1]] and r[3][0]['MainPID'] == ids[0], 'service, owner or PID')
        for service in r[3]:
            check(service['NRestarts'] == '0' and service['ActiveState'] == 'active'
                  and service['SubState'] == 'running' and service['Result'] == 'success'
                  and service['UnitFileState'] == 'enabled', 'service state')
    tasks = {}
    for name, pid in zip(('agent', 'eso', 'probe'), ids):
        obs = [r for r in samples if pid in r[9]]
        check(len(obs) > 1 and len({r[9][pid][1] for r in obs}) == 1, name+' continuity')
        delta = obs[-1][9][pid][0]-obs[0][9][pid][0]
        seconds = (obs[-1][0]-obs[0][0])/1e9
        tasks[name] = dict(samples=len(obs), span_s=seconds, one_core_pct=100*delta/obs[0][10]/seconds,
                           peak_rss_mib=max(r[9][pid][2] for r in obs)/2**20)
    a, b = [list(map(int, x[7].split()[1:9])) for x in (samples[0], samples[-1])]
    busy = 100*(1-(b[3]+b[4]-a[3]-a[4])/(sum(b)-sum(a)))
    return dict(checks=len(samples), tasks=tasks, all_cpu_busy_pct=busy,
                minimum_available_mib=min(int(r[8][2].split()[1]) for r in samples)/1024,
                journal_lines_delta=journal[-1][4]-journal[0][4], journal_same=journal[0][5]==journal[1][5],
                restarts=[int(x['NRestarts']) for x in samples[-1][3]], owner=ids[0])


def host_data(root, name, synced, owner):
    rows = [json.loads(l) for l in (root/(name+'.host')).read_text().splitlines()]
    check(rows[-1][2] == 'complete' and not named(rows, 'error'), 'incomplete host monitor')
    serial = [r[3] for r in rows if r[2] in ('fuser_privileged', 'fuser_privileged_end')]
    check(len(serial) == 2 and all(re.findall(r'(\d+)\s+F\S*\s+MicroXRCEAgent', out) == [owner]
          and len(out.splitlines()) == 2 for out in serial), 'privileged ownership not verified')
    control = named(rows, 'fc')
    records = defaultdict(list)
    for r in control:
        records[r[3]].append(r[4])
    arm, cmd = records['listener actuator_armed'], records['commander status']
    xrce, uorb = records['uxrce_dds_client status'], records['listener timesync_status']
    check(arm and cmd and xrce and uorb, 'missing PX4 evidence')
    check(all('Disarmed' in x and 'in failsafe: no' in x and 'Offboard' not in x for x in cmd),
          'commander')
    check(all(re.search(r'^\s*'+key+r': False$', x, re.M) for x in arm for key in
              ('armed', 'prearmed', 'termination', 'in_esc_calibration_mode')), 'actuator')
    check(all('Running, connected' in x and 'timesync converged: true' in x and
              'serial' in x for x in xrce), 'PX4 sync state')
    tx, rx = [[int(re.search(r'Payload '+k+r':\s*(\d+) B/s', x)[1]) for x in xrce]
              for k in ('tx', 'rx')]
    matches = []
    for raw in uorb:
        check(raw.count('source_protocol:') == 1 and 'source_protocol: 2' in raw, 'uORB instance')
        v = {k: int(x) for k, x in re.findall(r'^\s+(\w+): (-?\d+)', raw, re.M)}
        if v['remote_timestamp'] in synced:
            e, m = synced[v['remote_timestamp']]
            check(all(getattr(m, k) == val for k, val in v.items() if k != 'timestamp'), 'uORB vs CDR')
            matches.append(e.order)
    link = (root/(name+'-link.log')).read_text()
    hb = re.findall(r'^(\S+) HEARTBEAT \{type : 2, autopilot : 12, base_mode : (\d+), '
                    r'custom_mode : (\d+),', link, re.M)
    check(len(hb) == link.count('HEARTBEAT') == rows[-1][3] and all(not int(b) & 160
          and int(c) >> 16 & 255 != 6 for _, b, c in hb), 'heartbeats')
    beat = [datetime.fromisoformat(x) for x, _, _ in hb]
    check(all('Not logging' in x for x in records['logger status']), 'logger')
    return dict(heartbeats=len(hb), max_heartbeat_gap_s=max((b-a).total_seconds()
                for a, b in zip(beat, beat[1:])), xrce_checks=len(xrce), tx_bps=stats(tx),
                rx_bps=stats(rx), actuator_checks=len(arm), commander_checks=len(cmd),
                uorb_snapshots=len(uorb), uorb_exact_matches=matches,
                live_polls=len(named(rows, 'recorder')), crc_retries=len(named(rows, 'crc_retry')))


def baseline(root):
    def params(p):
        return dict(re.findall(r'^.{6}(\w+) \[-?\d+,\d+\] : (.+)$', p.read_text(), re.M))
    a, b, prior = [params(root/x) for x in ('begin-fc.txt', 'end-fc.txt', 'host/c2i-closing.txt')]
    versions = [(root/x).read_text() for x in ('begin-fc.txt', 'end-fc.txt')]
    identity = [dict(re.findall(r'^(PX4 git-hash|PX4 version|PX4GUID|HW arch|Build datetime): (.*)$',
                                raw, re.M)) for raw in versions]
    check(identity[0] == identity[1] and identity[0]['PX4 git-hash'] ==
          (root/'px4/versions.txt').read_text().splitlines()[0] and
          identity[0]['PX4 version'].startswith('Release 1.18.0') and
          identity[0]['PX4GUID'], 'firmware identity')
    check(len(a) == 1830 and a == b == prior, 'parameter change')
    for key, value in dict(SYS_HITL='0', UXRCE_DDS_DOM_ID='95', UXRCE_DDS_CFG='102',
                           SER_TEL2_BAUD='921600', UXRCE_DDS_SYNCT='1', UXRCE_DDS_PTCFG='1',
                           UXRCE_DDS_SYNCC='0', UXRCE_DDS_FLCTRL='0').items():
        check(a[key] == value, key)
    ros = [load(root/f'readback{n}.json') for n in (1, 2)]
    for r in ros:
        check(r['count'] == r['status_publishers'] == 1 and not r['fmu_in_with_publishers']
              and r['samples'] and r['params'] == dict(mode=0, enable_control_output=False,
              allow_placeholder_in_sitl=False, use_sim_time=False, state_timeout_ms=200,
              allocator_timeout_ms=250) and all(x[:3] == [0, 0, False] and x[-2:] == [False, False]
              for x in r['states']), 'readback')
    files = sorted((root/'schema').glob('*.msg'))
    check(len(files) == 11 and all(digest(f)+'  '+f.name in (root/(t+'-board.txt')).read_text()
          for f in files for t in ('begin', 'end')), 'message schema')
    return dict(parameters=len(a), sha256=hashlib.sha256(json.dumps(a, sort_keys=True).encode()).hexdigest(),
                ros_readbacks=[r['samples'] for r in ros], schemas=len(files))


def audit(root, name):
    window = root/name
    result = root/('replay-'+name)
    summary = load(result/'summary.json')
    check(not summary['synthetic'] and summary['scope'] == 'board95', 'wrong scope')
    check(digest(window/'events.bin') == summary['sha256'] and
          digest(root/(name+'.tgz')) == (root/(name+'.parts')).read_text().splitlines()[0], 'data hash')
    manifest = [x.split() for x in (window/'meta.txt').read_text().splitlines()]
    schemas = [schema(root/'schema'/(x[3].split('/')[-1]+'.msg')) for x in manifest
               if x[0] == 'topic' and int(x[1]) <= 10]
    model = Oracle()
    seq, synced, boundaries, events, resets = {}, {}, [], [], []
    acks, startup, later = Counter(), Counter(), Counter()
    faults = Counter()
    ticks = Counter()
    clock_transitions = []
    first = False
    order_count = Counter()
    last_mono = 0
    input_by_stamp = [{} for _ in STAMPS]
    previous = {}
    echoes_by_stamp = []
    echo_check = Counter()
    anomaly = Counter()
    gids = defaultdict(set)
    adjusted = []
    travel = []
    reset_tuple = None
    marks = []
    entries = []
    with (result/'decisions.csv').open() as f:
        for e, r in zip_longest(read_events(window/'events.bin'), csv.DictReader(f)):
            check(e and r and e.order == int(r['order']) and e.channel == int(r['channel']), 'trace')
            check(e.mono >= last_mono and e.wall > 0, ('invalid clock', e.order))
            last_mono = e.mono
            i = e.channel
            order_count[i] += 1
            if i == START:
                start = e.mono
            if i == END:
                end = e.mono
            t, w = (e.mono-start)/1e9, e.wall//1000
            adjusted.append(e.wall-e.mono)
            if i < TICK:
                check(i < 11 and e.publication != UNSUPPORTED and any(e.gid), 'control or missing GID')
                if i in seq:
                    check((e.gid, e.publication-1) == seq[i], ('source change/gap', e.order))
                gids[i].add(e.gid.hex())
                seq[i] = e.gid, e.publication
                m = decode(schemas[i], e.payload)
            old = model.ready
            if i == 8:
                synced[m.remote_timestamp] = e, m
                x = Sync(w, e.mono//1000, m.timestamp, m.remote_timestamp, m.observed_offset,
                         m.estimated_offset, m.round_trip_time, m.source_protocol)
                reason = model.sync(x)
                travel.append((e.wall-e.source)/1000)
                if reason not in ('first', 'trusted'):
                    marks.append(dict(order=e.order, elapsed_s=t, reason=reason, rtt_us=x.rtt,
                                      publication=e.publication, rmw_write_to_callback_us=travel[-1],
                                      rmw_receive_to_callback_us=(e.wall-e.received)/1000))
            elif i == 9:
                check(not any([m.requested_mode, m.active_mode, m.output_enabled, m.offboard_preparing,
                               *m.thrust_setpoint_frd, *m.torque_setpoint_frd]), 'output')
                faults[m.fault_flags] += 1
                check(not m.input_valid and m.fault_flags, 'unexpected bench health change')
                echoes_by_stamp.append((e.order, tuple(getattr(m, key) for key in STAMPS), echoes(m)))
            elif i == 10:
                check(not m.requested_mode and not m.active_mode, 'mode')
                events.append(dict(order=e.order, elapsed_s=t, sequence=m.event_sequence,
                                   fault=m.fault_flags, reset=m.reset_reason_flags, reason=m.reason))
            elif i < 8:
                stamp = getattr(m, 'timestamp_sample', m.timestamp)
                pub = m.timestamp
                input_by_stamp[i].setdefault(stamp, []).append((e.order, vector(i, m)))
                if pub <= 0 or stamp <= 0:
                    anomaly['zero'] += 1
                if stamp > pub:
                    anomaly['after_publish'] += 1
                if pub > w:
                    anomaly['future'] += 1
                if w-stamp > LIMIT[i]:
                    anomaly['age'] += 1
                if i in previous:
                    for kind, now, then in zip(('pub', 'stamp'), (pub, stamp), previous[i]):
                        if now <= then:
                            anomaly[kind+('_duplicate' if now == then else '_regression')] += 1
                previous[i] = pub, stamp
                if min(abs(w-pub), abs(LIMIT[i]-w+stamp)) <= 1000:
                    boundaries.append([e.order, i, w-pub, w-stamp, int(r['accepted'])])
                finite = all(map(math.isfinite, vector(i, m)))
                counters = None
                good = finite
                if i == 0:
                    good &= m.xy_valid and m.z_valid and m.v_xy_valid and m.v_z_valid
                    counters = m.xy_reset_counter, m.vxy_reset_counter, m.z_reset_counter, m.vz_reset_counter
                    if reset_tuple is not None and counters != reset_tuple:
                        resets.append(dict(t=t, previous=reset_tuple, current=counters, order=e.order))
                    reset_tuple = counters
                if i == 1:
                    counters = m.quat_reset_counter,
                    good &= .81 <= sum(q*q for q in m.q) <= 1.21
                if i == 3:
                    check(m.arming_state == 1 and not m.hil_state and not m.failsafe and
                          m.nav_state != 14 and m.nav_state_user_intention != 14, 'vehicle status')
                if i == 4:
                    good &= m.thrust_setpoint_achieved and m.torque_setpoint_achieved and not (
                        m.motor_stop_mask or m.handled_motor_failure_mask or m.actuator_group_preflight_check_active)
                reason = model.admit(i, pub, stamp, w, e.mono, good, finite, counters)
                check((reason in ('accepted', 'status_epoch')) == bool(int(r['accepted'])), e.order)
                if reason == 'untrusted':
                    (later if first else startup)[i] += 1
                elif int(r['accepted']):
                    acks[i] += 1
                    entries[-1]['first_by_channel_s'].setdefault(i, t)
            elif i == TICK:
                mask, fault = model.tick(w, e.mono)
                check([mask, fault, int(not fault)] == [int(r[x]) for x in ('mask', 'fault', 'input_valid')],
                      ('tick', e.order))
                if model.ready and fault == 34:
                    entries[-1].setdefault('first_baseline_tick_s', t)
                if fault & 64:
                    ticks['reacquisition' if first else 'initial'] += 1
            check(model.ready == bool(int(r['trusted'])), ('trust', e.order))
            if old != model.ready:
                clock_transitions.append((e.order, t, model.ready))
                if model.ready:
                    entries.append(dict(trusted_at_s=t, first_by_channel_s={}))
                else:
                    entries[-1]['lost_at_s'] = t
            first |= model.ready
    types = [x[3] for x in manifest if x[0] == 'topic']
    count, = [int(x[1]) for x in manifest if x[0] == 'graphs']
    graph = inspect_graph(window, count, start, gids, types)
    check(graph == summary['graph'] and not graph['unexpected_control_writers'], 'graph summary')
    check(sum(acks.values())+sum(startup.values())+sum(later.values()) ==
          sum(order_count[i] for i in range(8)), 'unexpected rejection')
    channels = {}
    for x in manifest:
        if x[0] != 'topic' or int(x[1]) >= 8:
            continue
        i, key = int(x[1]), x[2].split('/')[-1]
        total = order_count[i]
        check(summary['streams'][key]['accepted'] == acks[i] and
              summary['streams'][key]['total'] == total and
              total == acks[i]+startup[i]+later[i], 'business counts')
        channels[key] = dict(total=total, accepted=acks[i], initial=startup[i],
                             reacquisition=later[i], fraction=acks[i]/total if total else None)
    first_stamps = [min(d, default=0) for d in input_by_stamp]
    for order, stamps, obs in echoes_by_stamp:
        for i, (stamp, values) in enumerate(zip(stamps, obs, strict=True)):
            if stamp and stamp < first_stamps[i]:
                echo_check['before_coverage'] += 1
                continue
            options = input_by_stamp[i].get(stamp)
            check(stamp and options and len(options) == 1, ('missing or ambiguous echo', order, i))
            received, data = options[0]
            echo_check['matched'] += 1
            echo_check['probe_after_echo'] += int(received > order)
            for raw, value in zip(data, values, strict=True):
                check(raw == value or (math.isnan(raw) and math.isnan(value)), ('echo', order, i))
                echo_check['components'] += 1
    check(dict(echo_check) == summary['actual_c2i']['echo'], 'echo count')
    check(bool(anomaly) == ('raw_timestamp' in summary['issues']), 'raw timestamp result')
    check(len(boundaries) == sum(x.get('near_boundary_1ms', 0) for x in summary['streams'].values()),
          'boundary count')
    check({int(k): v for k, v in summary['actual_c2i']['faults'].items()} == faults, 'actual faults')
    check(len(synced) == order_count[8] and sum(order_count.values()) == summary['rows'], 'counts')
    check(all(int(x[2]) == order_count[int(x[1])] and x[3] == '0' for x in manifest
              if x[0] == 'count'), 'message loss event')
    check(all(b['sequence'] == a['sequence']+1 for a, b in zip(events, events[1:])), 'event gap')
    check(clock_transitions == [tuple(x[:3]) for x in summary['sync']['transitions']], 'transition trace')
    board = system_data([json.loads(l) for l in (window/'board.jsonl').read_text().splitlines()], start, end)
    flight = host_data(root, name, synced, board['owner'])
    return dict(baseline=baseline(root), flight=flight, board=board, transitions=clock_transitions,
                channels=channels,
                bad_sync=marks, epochs=entries, px4_dds_diagnostic_us=exchange_report(synced),
                rmw_write_to_callback_us=stats(travel), decoded=sum(
                    order_count[i] for i in range(11)), accepted=sum(acks.values()),
                startup_rejects=sum(startup.values()), loss_rejects=sum(later.values()),
                time_fault_ticks=ticks, raw_anomalies=anomaly, echo=echo_check,
                clock_difference_range_ns=max(adjusted)-min(adjusted),
                boundaries=boundaries, safety_events=events, estimator_resets=resets,
                issues=summary['issues'])


if __name__ == '__main__':
    print(json.dumps(audit(Path(sys.argv[1]), sys.argv[2] if len(sys.argv) > 2 else 'gate'),
                     indent=2, allow_nan=False))
