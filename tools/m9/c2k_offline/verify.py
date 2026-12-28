"""Verify the complete offline investigation bundle with Python 3.10+ only."""
import contextlib
import csv
import hashlib
import io
import json
import os
from pathlib import Path
import sys
import tempfile

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent)]
from c2j_audit import audit as validate_run
from c2k_format import check
import diagnose
import protection


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def rows(path):
    with path.open() as f:
        return list(csv.DictReader(f))


def equivalent(a, b):
    check(a.read_bytes() == b.read_bytes(), f'difference: {a.name}')


def isolated(folder):
    s = diagnose.read(folder/'isolation.json')
    check(s['interfaces'] == ['lo'] and all(s['current'][k] != s['parent'][k]
          for k in ('net', 'ipc', 'shm')), 'isolation')
    if folder.name == 'protection':
        check(s['domain'] == 93, 'domain')


def timing(root, tmp):
    source = root/'inputs'
    with contextlib.redirect_stdout(io.StringIO()):
        diagnose.main(source, tmp/'computed')
    for f in (tmp/'computed').iterdir():
        equivalent(f, root/'timing'/f.name)
    report = diagnose.read(root/'timing/timing.json')
    history = report['historical']
    check(sum(r['n'] for r in history['logs']) == 5776 and len(history['high']) == 8,
          'history coverage')
    check(sum(r['both'] for r in history['logs']) == 5, 'dual defects')
    raw = report['real']
    check(raw['negative_waits'] == [29], 'overlap count')
    z, b, c = [raw[k] for k in ('worst', 'adjacent', 'next')]
    # Independent directional lower bound. Only the next successful 1 Hz exchange
    # is needed: an Agent transmit stamp cannot precede its own FC request.
    for ppm in diagnose.DRIFTS:
        allowance = 2 + ((c['t3']-z['t0'])*ppm+999999)//1000000
        lower = max(0, (z['remote']-z['t0'])-(c['remote']-c['t0'])-allowance-1)
        check(lower <= z[f'pre_min_{ppm}ppm'], 'later-exchange bound')
        if ppm == 500:
            check(lower == z['pre_min_500ppm'] == 8626, '500 ppm')
    check(c['t0']-z['t3'] == 1001287 and c['t0']-b['t3'] == 993454, 'timer relation')
    check(z['pre_min_1000ppm'] == 8119 and z['payload_floor_us'] == 1892 and
          z['payload_fifo_us'] == 4419, 'bounds')
    check(z['group_write_span_ns'] == 350875 and z['business_bytes_500us'] == 486,
          'wire pressure')
    isolated(root/'transport')
    trace = rows(root/'transport/transport.csv')
    check(len(trace) == 35, 'transport rows')
    inputs = rows(root/'timing/exchanges.csv')
    for i, (p, x) in enumerate(zip(inputs, trace[:30], strict=True), 1):
        check(p['t3'] == x['finish_fc_us'] and p['rtt'] == x['rtt_us'] and
              i == int(x['reply']) and int(x['converged']), 'client inversion')
    check([(r['test'], r['request'], r['reply'], r['sync_return']) for r in trace[30:-1]] == [
        ('deadline', '28', '0', '0'), ('late_reply', '29', '28', '1'),
        ('ordinary_poll', '0', '29', '-1'), ('next_exchange', '30', '30', '1')], 'retry')
    check(trace[31]['synthetic_filter_step_us'] == '0' and trace[31]['converged'] == '1',
          'filter response')
    check(trace[-1]['latest_send_xrce_bytes'] == '552' and
          trace[-1]['latest_send_framed_bytes'] == '559', 'size fixture')
    equivalent(source/'px4/session.c', source/'vendor/client/src/c/core/session/session.c')
    print('Verified 30 exchanges, conditional timing bounds, 13 historical logs and in-memory retry.')


def regress(root):
    folder = root/'controls'
    baseline = validate_run(root/'inputs/baseline_J', False)
    reruns = [validate_run(folder/f'control{i}', True) for i in range(1, 4)]
    check(dict(baseline=baseline, repaired=reruns) == diagnose.read(folder/'comparison.json'),
          'regression summary')
    for i, run in enumerate(reruns, 1):
        summary = diagnose.read(folder/f'control{i}/summary.json')
        scope = summary['scope']
        check(not summary['commands'] and scope['source_guard'] and scope['interfaces'] == ['lo'] and
              scope['domain'] == 93 and scope['network'] != scope['parent_network'] and
              scope['shm'] != scope['parent_shm'], 'control isolation')
        n = run['cold_frames']+sum(x['frames'] for x in run['shots'].values())
        check(run['cases'] == 100 and run['false_valid'] == 0 and n == 102 and
              run['fresh_controls'] == 110 and not run['nonzero_mode_or_output'], 'control frame counts')
    print('Verified 3 original C2-J regressions, stale false positives 0/306, fresh 330/330.')


def protections(root, tmp):
    work = root/'protection'
    isolated(work)
    repeats = diagnose.read(root/'checks/repeat-digests.json')
    files = {str(p.relative_to(work)): sha(p) for p in work.rglob('*')
             if p.is_file() and (p.suffix in ('.csv', '.bin') or p.name == 'suite.json')}
    check(len(files) == 290 and files == repeats, 'repeated run digests')
    initial = Path.cwd()
    try:
        os.chdir(work)
        with contextlib.redirect_stdout(io.StringIO()):
            totals, result, tags, phase = protection.suite(root/'inputs', None)
    finally:
        os.chdir(initial)
    check(len(result) == 144 and totals['synthetic'] == 85 and len(phase) == 53, 'case coverage')
    diagnose.save(tmp/'suite.json', dict(totals=totals, results=result))
    diagnose.save_csv(tmp/'tagged.csv', tags)
    diagnose.save_csv(tmp/'phase.csv', phase)
    for name in ('suite.json', 'tagged.csv', 'phase.csv'):
        equivalent(tmp/name, work/name)
    check(sha(root/'checks/c2k_instrumented.cpp') ==
          'e2210485fc716c12e72b06405c05c05c94969be8d3b449b8ba37b6ed6f18ce8c', 'driver')
    check(sha(root/'source/src/pregme_control/src/pregme_control_node.cpp') ==
          'e43faa9aa26d6738c1ee00ee7199b16566be4d5419195f9fd0056fcd1268ec30', 'node')
    check(sha(root/'source/src/pregme_control/include/pregme_control/source_time_guard.hpp') ==
          'edae9a38683b140dca1f5f3a47e4f4dc06ca8a0972a19ee3326b55d27a66f9ee', 'guard')
    for k, accepted, faults in (('recorded', 13529, 151), ('field9999', 13105, 193),
            ('field10000', 13529, 151), ('omit28', 14032, 101), ('omit29', 13098, 194),
            ('omit28_29', 14032, 101)):
        m = result[k]['counts']
        check(m['accepted'] == accepted and m['time_fault'] == faults and
              m['inputs'] == 15016 and m['valid'] == 0, k)
    check(all(r['time_fault_ticks'] == 50 and 50 <= r['invalid_ticks'] <= 75 for r in phase),
          'phase sweep')
    print('Verified 1 original trace, 5 counterfactuals, 85 edge cases and 53 status phases.')


def main(root):
    root = root.resolve()
    with tempfile.TemporaryDirectory(prefix='k2-review-') as tmp:
        timing(root, Path(tmp))
        regress(root)
        protections(root, Path(tmp))
    print('Audit reproducible. K1 continuity still FAILED. No deployment decision.')


if __name__ == '__main__':
    main(Path(sys.argv[1]) if len(sys.argv) > 1 else HERE.parents[3])
