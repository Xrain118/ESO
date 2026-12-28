#!/usr/bin/env python3
"""Recompute the C2-I and C2-J comparison from the raw CSVs without ROS."""
import argparse
from collections import defaultdict
import csv
import json
from pathlib import Path

LIMIT = (200000, 200000, 200000, 750000, 250000, 200000, 200000, 200000)
ECHO = ('local_position_timestamp_sample', 'attitude_timestamp_sample',
        'angular_velocity_timestamp_sample', 'vehicle_status_timestamp', 'allocator_timestamp',
        'reference_timestamp', 'native_thrust_timestamp_sample', 'native_torque_timestamp_sample')
SHOTS = ('H_invalid', 'H_toggle_only', 'valid_zero_residual_a', 'valid_zero_residual_b')


def require(cond, where):
    if not cond:
        raise ValueError(str(where))


def read(path):
    with path.open() as f:
        return list(csv.DictReader(f))


def audit(folder, guarded):
    rows = read(folder/'frames.csv')
    injections = read(folder/'injections.csv')
    graph = read(folder/'graph.csv')
    events = read(folder/'events.csv')
    cases = defaultdict(list)
    for row in rows:
        cases[row['case']].append(row)
        require(not any(float(row[k]) for k in
                        ('requested', 'active', 'output', 'preparing', 'thx', 'thy', 'thz', 'tqx', 'tqy', 'tqz')),
                row)
        require(bool(int(row['input_valid'])) == (int(row['fault']) == 0), row)
    require(len(graph) > 100 and all(r['control_writers'] == '[]' and
            r['writers'] == r['nodes'] == '1' for r in graph), 'graph')
    require(events and all(int(e['sequence']) == i and e['requested'] == e['active'] == '0'
                           for i, e in enumerate(events, int(events[0]['sequence']))), 'events')
    count_valid = lambda rows: sum(int(r['input_valid']) for r in rows)
    cold = cases['cold_all_stale']
    require(len(cold) >= 15, 'short cold case')
    cold_inputs = [s for s in injections if s['case'] == 'cold_all_stale']
    require({int(s['index']) for s in cold_inputs} == set(range(8)) and
            all(int(s['wall_us'])-int(s['stamp_us']) > 6000000 for s in cold_inputs), 'cold input')
    if guarded:
        require(all(not int(r['validity']) and not any(int(r[k]) for k in ECHO)
                    for r in cold), 'cold sample cached')
    shots = {}
    for case in SHOTS:
        window = cases[case]
        require(len(window) >= 15, case)
        stamps = [int(s['stamp_us']) for s in injections if s['case'] == 'gap_'+case and s['index'] == '4']
        shot, = [s for s in injections if s['case'] == case and s['index'] == '4']
        stamp = int(shot['stamp_us'])
        age = int(shot['wall_us']) - stamp
        require(stamps == [stamp-18334] and 6900000 < age < 7000000, shot)
        hits = sum(int(r['allocator_timestamp']) == stamp for r in window)
        shots[case] = dict(age_us=age, frames=len(window), echoes=hits, valid=count_valid(window))
        if guarded:
            require(all(int(r['allocator_timestamp']) == stamps[0] and not int(r['validity']) & 16
                        and int(r['fault']) & 32 for r in window), case)
            require(all(int(r['fault']) & 64 for r in window[-8:]), case)
    false_valid = sum(s['valid'] for s in shots.values()) + count_valid(cold)
    result = dict(frames=len(rows), injections=len(injections), graphs=len(graph), events=len(events),
                  cold_frames=len(cold), cold_valid=count_valid(cold), shots=shots,
                  false_valid=false_valid, nonzero_mode_or_output=0)
    if not guarded:
        require(false_valid > 0 and all(s['echoes'] for s in shots.values()), 'no baseline failure')
        return result

    require(false_valid == 0, result)
    # Check every positive validity bit, not just the named historical cases.
    # The status timestamp can be slightly later than the internal tick.
    max_age = [0]*8
    for r in rows:
        for j, key in enumerate(ECHO):
            if int(r['validity']) & (1 << j):
                age = int(r['status_us']) - int(r[key])
                require(0 <= age <= LIMIT[j], (key, age, r))
                max_age[j] = max(max_age[j], age)
    queue, = [r for r in injections if r['case'] == 'pre_epoch_status' and r['index'] == '3']
    queue_age = int(queue['wall_us']) - int(queue['stamp_us'])
    require(0 < queue_age < LIMIT[3] and cases['pre_epoch_status'] and all(
            r['vehicle_status_timestamp'] == '0' and not int(r['input_valid'])
            for r in cases['pre_epoch_status']), 'old queue')
    fresh = cases['healthy_control']
    require(len(fresh) >= 90 and count_valid(fresh) == len(fresh) and
            all(int(r['validity']) == 255 for r in fresh), 'fresh controls')
    for label in ('no_sync', 'one_sync', 'advancing_old', 'stale_vehicle_rollback',
                  'pre_epoch_status', 'lost_bad_offset', 'lost_bad_rtt', 'lost_mavlink',
                  'lost_stale_sync', 'lost_off'):
        require(len(cases[label]) >= 4 and all(not int(r['input_valid']) and int(r['fault']) & 64
                                              for r in cases[label][-3:]), label)
    require(len([name for name in cases if name.startswith('future_')]) == 8, 'future coverage')
    result.update(positive_bit_max_age_us=max_age, pre_epoch_status_age_us=queue_age,
                  fresh_controls=len(fresh), cases=len(cases)-1)
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('baseline', type=Path)
    parser.add_argument('replays', nargs='+', type=Path)
    args = parser.parse_args()
    print(json.dumps(dict(baseline=audit(args.baseline, False),
                          repaired=[audit(path, True) for path in args.replays]), indent=2))
