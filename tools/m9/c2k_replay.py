"""Replay K1 raw CDR with the actual C2-J node and audit it independently."""
from collections import Counter, defaultdict
import csv
import hashlib
import itertools
import json
import math
from pathlib import Path
import statistics
import subprocess
import sys

from c2k_format import check, isolation, read_events, TICK, START, END, UNSUPPORTED
from c2k_oracle import LIMIT, Oracle, Sync


def stats(xs):
    xs = sorted(xs)
    if not xs:
        return None
    return dict(n=len(xs), min=xs[0], median=statistics.median(xs),
                p99=xs[math.ceil(len(xs)*.99)-1], max=xs[-1])


def gaps(times):
    return stats([(b-a)/1e6 for a, b in zip(times, times[1:])])


def vector(i, m):
    if i == 0:
        return (m.x, m.y, m.z, m.vx, m.vy, m.vz)
    if i == 1:
        return tuple(m.q)
    if i in (2, 6, 7):
        return tuple(m.xyz)
    if i == 3:
        return ()
    if i == 4:
        return (*m.unallocated_thrust, *m.unallocated_torque)
    return (m.x, m.y, m.z, m.vx, m.vy, m.vz, *m.acceleration, m.yaw, m.yawspeed)


def echoes(m):
    return [(*m.position_ned, *m.velocity_ned), tuple(m.attitude_wxyz),
            tuple(m.angular_velocity_frd), (), (*m.unallocated_thrust_frd, *m.unallocated_torque_frd),
            (*m.reference_position_ned, *m.reference_velocity_ned, *m.reference_acceleration_ned,
             m.reference_yaw_ned, m.reference_yawspeed_ned), tuple(m.native_thrust_setpoint_frd),
            tuple(m.native_torque_setpoint_frd)]


def echo_audit(statuses, inputs, keys):
    counts = Counter()
    for t, stamps, observed in statuses:
        for i, (stamp, values) in enumerate(zip(stamps, observed)):
            if not stamp:
                counts['zero'] += 1
                continue
            options = inputs[i].get(stamp, [])
            if not options:
                counts['before_coverage' if stamp < min(inputs[i], default=0) else 'unmatched'] += 1
                continue
            if len(options) != 1:
                counts['ambiguous'] += 1
                continue
            arrival, raw = options[0]
            counts['probe_after_echo'] += int(arrival > t)
            counts['matched'] += 1
            for a, b in zip(raw, values, strict=True):
                counts['components'] += 1
                if not (a == b or (math.isnan(a) and math.isnan(b))):
                    counts['different_'+keys[i]] += 1
    return counts


def inspect_graph(window, count, start, gids, types):
    snapshots = [list(map(int, line.split())) for line in
                 (window/'graph.txt').read_text().splitlines()]
    check(count == len(snapshots) and all(len(x) == 16 and x[0] == j+1
                                          for j, x in enumerate(snapshots)), 'graph sequence')
    snapshots_after = [x for x in snapshots if x[1]-start >= 2e9]
    publishers, readers, candidates = defaultdict(set), Counter(), Counter()
    errors = Counter()
    for line in (window/'endpoints.txt').read_text().splitlines():
        n, ix, kind, who, typ, gid, rel, dur, _ = line.split()
        n, i = int(n), int(ix)
        if typ != types[i]:
            errors['type'] += 1
        if kind == 'P':
            publishers[i].add(gid)
            if rel not in ('1', '2') or dur not in ('1', '2'):
                errors['unknown_qos'] += 1
        elif who == 'c2k_recorder':
            if (rel, dur) != ('2', '2'):
                errors['recorder_qos'] += 1
            readers[n, i] += 1
        elif who == 'pregme_control':
            candidates[n, i] += 1
    for j, actual in gids.items():
        if j < 11 and actual - publishers[j]:
            errors['gid_not_in_graph'] += 1
    return dict(samples=len(snapshots), after_discovery=len(snapshots_after),
                unexpected_control_writers=sum(x[3] for x in snapshots),
                missing_eso=sum(x[2] != 1 for x in snapshots_after),
                not_single_after_2s=[sum(x[4+i] != 1 for x in snapshots_after) for i in range(11)],
                bad_recorder_count=sum(readers[x[0], i] != 1 for x in snapshots_after for i in range(11)),
                eso_missing_8=sum(candidates[x[0], i] != 1 for x in snapshots_after for i in range(8)),
                eso_sync_readers=sum(candidates[x[0], 8] for x in snapshots_after),
                max_writers=[max(x[4+i] for x in snapshots) for i in range(11)],
                graph_gids=[len(publishers[i]) for i in range(11)], endpoint_errors=errors,
                gap_ms=gaps([x[1] for x in snapshots]))


def audit(window):
    from rclpy.serialization import deserialize_message
    from eso_interfaces.msg import SafetyEvent
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    from check_px4_dds_inputs import INPUTS, PregmeStatus, px, valid
    names = list(INPUTS) + ['timesync_status', 'eso', 'safety_event']
    types = [v[0] for v in INPUTS.values()] + [px.TimesyncStatus, PregmeStatus, SafetyEvent]
    echo = [x[1] for x in INPUTS.values()]
    lines = [line.split() for line in (window/'meta.txt').read_text().splitlines()]
    meta = {a[0]: ' '.join(a[1:]) for a in lines if a[0] not in ('topic', 'count')}
    expected = {int(a[1]): (int(a[2]), int(a[3])) for a in lines if a[0] == 'count'}
    type_names = [a[3] for a in lines if a[0] == 'topic']
    check(meta['format'] == '1' and len(expected) == 19, 'metadata')
    check([c.__module__.split('.')[0]+'/msg/'+c.__name__ for c in types] == type_names[:11], 'types')
    fixture = meta['scope'] == 'fixture93'
    check(fixture or meta['scope'] == 'board95', 'unknown source')
    model = Oracle()
    counts, decisions, rates, rejected = Counter(), Counter(), Counter(), defaultdict(Counter)
    checks, mismatches, safety, physical = Counter(), Counter(), Counter(), Counter()
    faults, actual_faults, masks, actual_masks = Counter(), Counter(), Counter(), Counter()
    protocols, sync_reasons, sources = Counter(), Counter(), defaultdict(set)
    last_seq, seq_errors, unsupported = {}, Counter(), Counter()
    times, ages, pub_ages, align = defaultdict(list), defaultdict(list), defaultdict(list), []
    inputs, statuses = [defaultdict(list) for _ in range(8)], []
    syncs, transitions, boundary = [], [], Counter()
    raw_checks, data_valid = defaultdict(Counter), Counter()
    previous_raw = {}
    start = trusted_ns = entered = first = 0
    first_input = [None]*8
    accepted_after = [0]*8
    loss_details = []
    def compare(name, a, b, order):
        checks[name] += 1
        if a != b:
            mismatches[name] += 1
            print(order, name, a, b, file=err)
    with open('decisions.csv') as f, open('differences.txt', 'x') as err, \
            open('sync.csv', 'x') as sy, open('channels.csv', 'x') as ch, \
            open('ticks.csv', 'x') as ticks:
        sync_csv = csv.writer(sy)
        sync_csv.writerow('order mono_ns wall_ns protocol stamp remote observed estimated rtt '
                          'stamp_age_us remote_age_us residual_us reason trusted'.split())
        channels_csv = csv.writer(ch)
        channels_csv.writerow('order channel mono_ns wall_ns publication_us stamp_us age_us '
                              'arrival_budget_us content_valid result boundary'.split())
        ticks_csv = csv.writer(ticks)
        ticks_csv.writerow('order mono_ns wall_ns trusted mask fault input_valid'.split())
        rows = csv.DictReader(f)
        for e, row in itertools.zip_longest(read_events(window/'events.bin'), rows):
            check(e is not None and row is not None, 'different event counts')
            i, t, w, s = e.channel, e.mono, e.wall//1000, e.mono//1000
            d = {k: int(v) for k, v in row.items()}
            check(d['order'] == e.order and d['channel'] == i, 'different event order')
            before = model.ready
            counts[i] += 1
            times[i].append(t)
            if i < TICK:
                check(i < 11, 'control delivery')
                sources[i].add(e.gid.hex())
                if not any(e.gid):
                    seq_errors['empty_gid'] += 1
                for field in ('publication', 'reception'):
                    number = getattr(e, field)
                    key = (i, e.gid if field == 'publication' else None, field)
                    if number == UNSUPPORTED:
                        unsupported[field] += 1
                    elif key in last_seq and number != last_seq[key]+1:
                        seq_errors[f'{names[i]}_{field}'] += 1
                        loss_details.append([e.order, names[i], field, last_seq[key], number])
                    last_seq[key] = number
                m = deserialize_message(e.payload, types[i])
            reason = ''
            if i == START:
                start = t
            elif i == END:
                end = t
            elif i == TICK:
                mask, fault = model.tick(w, t)
                compare('validity', mask, d['mask'], e.order)
                compare('faults', fault, d['fault'], e.order)
                compare('input_valid', int(fault == 0), d['input_valid'], e.order)
                faults[d['fault']] += 1
                masks[d['mask']] += 1
                ticks_csv.writerow([e.order, t, e.wall, d['trusted'], d['mask'], d['fault'],
                                    d['input_valid']])
            elif i == 8:
                x = Sync(w, s, m.timestamp, m.remote_timestamp, m.observed_offset, m.estimated_offset,
                         m.round_trip_time, m.source_protocol)
                protocols[x.protocol] += 1
                syncs.append(x)
                reason = model.sync(x)
                sync_reasons[reason] += 1
                sync_csv.writerow([e.order, t, e.wall, x.protocol, x.stamp, x.remote, x.observed,
                                   x.estimate, x.rtt, w-x.stamp, w-x.remote, abs(x.observed-x.estimate),
                                   reason, int(model.ready)])
            elif i == 9:
                actual_faults[m.fault_flags] += 1
                actual_masks[m.validity_flags] += 1
                safety['input_valid'] += int(m.input_valid)
                safety['mode'] += int(bool(m.requested_mode or m.active_mode))
                safety['output'] += int(m.output_enabled)
                safety['preparing'] += int(m.offboard_preparing)
                safety['nonzero'] += int(any((*m.thrust_setpoint_frd, *m.torque_setpoint_frd)))
                safety['overrides'] += int(m.has_placeholder or m.simulation_context_valid)
                statuses.append((t, [getattr(m, k) for k in echo], echoes(m)))
            elif i == 10:
                safety['event_mode'] += int(bool(m.requested_mode or m.active_mode))
            else:
                pub = m.timestamp
                stamp = getattr(m, 'timestamp_sample', pub)
                values = vector(i, m)
                content = valid(m)
                data_valid[i] += int(content)
                inputs[i][stamp].append((t, values))
                counters = None
                if i == 0:
                    counters = (m.xy_reset_counter, m.z_reset_counter,
                                m.vxy_reset_counter, m.vz_reset_counter)
                    physical['xy_invalid'] += int(not m.xy_valid)
                    physical['vxy_invalid'] += int(not m.v_xy_valid)
                elif i == 1:
                    counters = (m.quat_reset_counter,)
                elif i == 3:
                    safety['vehicle_unsafe'] += int(m.arming_state != m.ARMING_STATE_DISARMED or
                                                   m.hil_state or m.failsafe or
                                                   m.nav_state == m.NAVIGATION_STATE_OFFBOARD)
                    physical['preflight_failed'] += int(not m.pre_flight_checks_pass)
                elif i == 4:
                    physical['torque_unachieved'] += int(not m.torque_setpoint_achieved)
                    physical['thrust_unachieved'] += int(not m.thrust_setpoint_achieved)
                age = w-stamp
                ages[i].append(age)
                pub_ages[i].append(w-pub)
                near = min(abs(w-pub), abs(LIMIT[i]-age)) <= 1000
                boundary[i] += int(near)
                for bad, key in [(not stamp or not pub, 'zero'), (stamp > pub, 'sample_after_publish'),
                                 (pub > w, 'future'), (age > LIMIT[i], 'age')]:
                    if bad:
                        raw_checks[i][key] += 1
                if i in previous_raw:
                    old_pub, old_sample = previous_raw[i]
                    for key, new, old in (('publication', pub, old_pub), ('sample', stamp, old_sample)):
                        if new <= old:
                            raw_checks[i][key+('_duplicate' if new == old else '_regression')] += 1
                previous_raw[i] = pub, stamp
                if model.ready:
                    accepted_after[i] += 1
                reason = model.admit(i, pub, stamp, w, t, content,
                                     all(map(math.isfinite, values)), counters, getattr(m, 'failsafe', False))
                allowed = reason in ('accepted', 'status_epoch')
                if allowed and first_input[i] is None:
                    first_input[i] = (t-start)/1e9
                if not allowed:
                    rejected[i][reason] += 1
                else:
                    rates[i] += 1
                if d['accepted'] != allowed:
                    decisions['false_accept' if d['accepted'] else 'false_reject'] += 1
                c = model.channels[i]
                compare('admit', int(allowed), d['accepted'], e.order)
                compare('watermark', c.stamp, d['high_water'], e.order)
                compare('rejected', int(c.rejected), d['rejected'], e.order)
                compare('latched', int(c.latched), d['latched'], e.order)
                channels_csv.writerow([e.order, i, t, e.wall, pub, stamp, age, LIMIT[i]-age,
                                       int(content), reason, int(near)])
            compare('trusted', int(model.ready), d['trusted'], e.order)
            if i <= 8 or i == TICK:
                align.append(e.wall-t)
            if model.ready != before:
                transitions.append([e.order, (t-start)/1e9, model.ready, reason or 'clock'])
                if model.ready:
                    entered = t
                    first = first or t
                else:
                    trusted_ns += t-entered
    check(sum(counts.values()) == int(meta['rows']) and
          all(expected[i][0] == counts[i] for i in range(19)), 'row count')
    if model.ready:
        trusted_ns += end-entered
    graph = inspect_graph(window, int(meta['graphs']), start, sources, type_names)
    echo_stats = echo_audit(statuses, inputs, echo)
    streams = {}
    for i, name in enumerate(names):
        stream = streams[name] = dict(total=counts[i], gap_ms=gaps(times[i]),
                                     delivery_gids=len(sources[i]))
        if times[i]:
            stream.update(first_delay_ms=(times[i][0]-start)/1e6, end_gap_ms=(end-times[i][-1])/1e6)
        if i < 8:
            stream.update(accepted=rates[i], rejected=rejected[i], content_valid=data_valid[i],
                          raw_anomalies=raw_checks[i], first_accepted_s=first_input[i],
                          timing_fraction=rates[i]/counts[i] if counts[i] else None,
                          post_trust_fraction=(rates[i]/accepted_after[i] if accepted_after[i] else None),
                          sample_age_us=stats(ages[i]), publication_age_us=stats(pub_ages[i]),
                          near_boundary_1ms=boundary[i], limit_us=LIMIT[i])
    first_delay = (first-start)/1e9 if first else None
    qualified = (first_delay is not None and first_delay <= 30 and len(transitions) == 1 and
                 set(protocols) == {2} and set(sync_reasons) <= {'first', 'trusted'})
    issues = []
    if not qualified:
        issues.append('sync')
    if meta['result'] != 'complete' or end-start < int(meta['duration_s'])*10**9:
        issues.append('window')
    if seq_errors or any(v[1] for v in expected.values()) or any(len(sources[i]) != 1 for i in range(10)):
        issues.append('loss_or_source')
    if (not graph['after_discovery'] or graph['unexpected_control_writers'] or graph['missing_eso']
            or graph['endpoint_errors'] or any(graph['not_single_after_2s']) or graph['bad_recorder_count']
            or graph['eso_missing_8'] or graph['eso_sync_readers']):
        issues.append('graph')
    if any(v for k, v in safety.items() if k != 'input_valid'):
        issues.append('safety')
    if any(v for k, v in echo_stats.items() if k.startswith('different_') or
           k in ('unmatched', 'ambiguous')):
        issues.append('echo')
    if not gaps(times[TICK]) or gaps(times[TICK])['max'] >= 40 or any(
            not times[i] or not gaps(times[i]) or gaps(times[i])['max'] > LIMIT[i]/1000 or
            (end-times[i][-1])/1000 > LIMIT[i] for i in range(8)):
        issues.append('gap')
    if any(set(rejected[i])-{'untrusted'} for i in range(8)):
        issues.append('timestamp_rejection')
    if any(raw_checks.values()):
        issues.append('raw_timestamp')
    if mismatches or decisions:
        issues.append('audit')
    sync_report = dict(protocols=protocols, reasons=sync_reasons, first_trusted_s=first_delay,
                       transitions=transitions, trusted_fraction=trusted_ns/(end-start),
                       rtt_us=stats(x.rtt for x in syncs), residual_us=stats(
                           abs(x.observed-x.estimate) for x in syncs),
                       skew_us=stats(abs(x.stamp-x.remote) for x in syncs),
                       stamp_age_us=stats(x.wall-x.stamp for x in syncs),
                       remote_age_us=stats(x.wall-x.remote for x in syncs),
                       estimate_step_us=stats(abs(x.estimate-y.estimate) for x, y in zip(syncs, syncs[1:])),
                       qualified=qualified)
    return dict(scope=meta['scope'], requested_s=int(meta['duration_s']), elapsed_s=(end-start)/1e9,
                rows=sum(counts.values()), recorder_result=meta['result'], issues=issues, sync=sync_report,
                streams=streams, graph=graph, actual_c2i=dict(faults=actual_faults, masks=actual_masks,
                time_faults=sum(v for k, v in actual_faults.items() if k & 64),
                safety=safety, physical=physical, echo=echo_stats),
                replay_c2j=dict(ticks=counts[TICK], tick_gap_ms=gaps(times[TICK]),
                                faults=faults, masks=masks, time_faults=sum(
                                    v for k, v in faults.items() if k & 64), valid=faults[0]),
                audit=dict(checks=checks, mismatches=mismatches,
                           false_accept=decisions['false_accept'], false_reject=decisions['false_reject']),
                sequences=dict(errors=seq_errors, details=loss_details, unsupported=unsupported,
                               rmw_reported_lost=sum(v[1] for v in expected.values())),
                wall_minus_steady_range_ms=(max(align)-min(align))/1e6 if align else None,
                sha256=hashlib.sha256((window/'events.bin').read_bytes()).hexdigest(), synthetic=fixture)


def main(window, install):
    isolation()
    cfg = Path(__file__).resolve().parents[2]/'config/px4_v118_readonly.yaml'
    check(hashlib.sha256(cfg.read_bytes()).hexdigest() ==
          '2d381ccc2d8e4c16806836497b0fb7e678280d972c6b92d2dd7ba523ca40e4d1', 'wrong config')
    subprocess.run([install.parent/'c2k_replay', window/'events.bin', cfg], check=True)
    result = audit(window)
    Path('summary.json').write_text(json.dumps(result, indent=2, allow_nan=False)+'\n')
    print(json.dumps({k: result[k] for k in ('scope', 'issues', 'sync', 'replay_c2j', 'audit')}))
    check(not result['audit']['mismatches'], 'independent audit mismatch')
    if result['synthetic']:
        check(len(result['sync']['transitions']) == 5 and result['sync']['protocols'][1] == 1
              and result['replay_c2j']['valid'] > 0, 'fixture coverage')
        reasons = set().union(*(set(x.get('rejected', {})) for x in result['streams'].values()))
        check({'untrusted', 'zero', 'future', 'sample_after_publish', 'age', 'duplicate',
               'regression', 'pre_epoch'} <= reasons, reasons)


if __name__ == '__main__':
    main(*map(Path, sys.argv[1:]))
