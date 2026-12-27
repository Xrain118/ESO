"""Additional D4.1 checks against the frozen D4 mirror and two numerical oracles."""
import argparse
from collections import Counter
from pathlib import Path
import subprocess
import sys
import numpy as np

from decode import C, read_session, lifecycle
from tools.calibration.common import check, load, save, sha
from tools.calibration.replay import Engine
from tools.m9_d4.contract import TOPICS, V, Q, W, S, A, F, T, H, D0, tab
from tools.m9_d4.time_audit import Mirror, source, select
from tools.m9_d4.observer_replay import calculate, vector, check_trace, close


def gate(m):
    mask = sum(1 << TOPICS.index(k) for k in m.g.current)
    flags = sum(bit for k, bit in [(V, 2), (Q, 4), (W, 8), (S, 16), (A, 32), (F, 4096), (T, 8192)]
                if k not in m.g.current and (m.mode or k not in (F, T)))
    if m.order or not m.g.ready:
        flags |= 64
    if m.reset:
        flags |= 128
    if m.nonfinite & ({V, Q, W, A} | ({F, T} if m.mode else set())):
        flags |= 256
    return mask, flags | (524288 if m.failsafe else 0)


def compare_fields(r, **expected):
    for k, value in expected.items():
        check(r[k] == value, f"seq={r['seq']} {k} observed={r[k]} expected={value}")


def sample(q):
    if not q:
        return [0]*4
    x, y, b = q['_expiry']
    return [source(q), b, y-b, x-source(q)]


def safety(r, h, previous):
    compare_fields(r, active_mode=r['mode'], requested_mode=r['mode'], output_enabled=False,
                   offboard_preparing=False, thrust_setpoint_frd=[0]*3, torque_setpoint_frd=[0]*3,
                   fixture_id=C['scope'], has_placeholder=True, timestamp=r['wall_us'],
                   parameter_set_sha256=h['parameter_set_sha256'],
                   fixture_watermark=f"{h['identity']}:{h['version']}:{h['parameter_set_sha256'][:12]}",
                   shadow_status_interval_ns=(r['steady_us']-previous)*1000 if previous else 0)


def verify_path(rows, h, initial):
    m = Mirror(h)
    m.mode = initial
    history = 0
    previous = 0
    groups = {V: [], W: []}
    clears = []
    for i, record in enumerate(rows, 1):
        r = record.copy()
        k = r['topic']
        number, losses, high = m.clears, m.g.losses, m.g.high.get(k, 0)
        prev = m.held.get(k, [])
        candidates = m.hist
        if k == 'mode':
            # Rejected parameter batches do not change the observed mode.
            check(not r['accepted_request'] or (r['request_present'] and r['request'] in (0, 1)),
                  '非法切换')
            r['mode'] = r['request'] if r['accepted_request'] else m.mode
        d = m.feed(r)
        mask, flags = gate(m)
        latch = m.reset
        if k == H:
            mask, flags, latch = r['_mask'], r['_faults'] & ~134217728, r['_reset']
            compare_fields(r, input_valid=r['_valid'], validity_flags=mask, fault_flags=r['_faults'],
                           reset_reason_flags=latch, reset_count=m.resets,
                           eso_fault_count=m.faults, eso_update_count=m.updates)
            safety(r, h, previous)
            previous = r['steady_us']
        elif k == 'mode':
            mask = flags = latch = 0
        clear = 'none'
        if m.clears != number:
            history = 0
            clear = ('mode' if k == 'mode' else 'epoch' if m.g.losses > losses else
                     'observation_failed' if d == 'pair_or_dt' else
                     'held_expired' if (m.timing or (k == H and r['_faults'] & 134217728)) else 'gate')
            clears.append(dict(seq=i, reason=clear, flags=flags, id=m.clears-1))
        if (k in TOPICS[:8] and d in ('accepted', 'initialized', 'integrated')
                and m.mode and not flags and not m.timing and k in m.g.current and source(r) >= m.floor):
            history |= 1 << TOPICS.index(k)
        compare_fields(record, seq=i, decision=d, mode=m.mode, high_us=high, trusted=m.g.ready,
                       epoch=m.g.epoch, epoch_floor_us=m.g.floor if m.g.anchor else 0, floor_us=m.floor,
                       clear_id=m.clears-1, clear_code=C['clear'].index(clear), history=history,
                       running=m.running, gated=k != 'mode', gate_mask=mask, gate_flags=flags,
                       reset_latch=latch, resets=m.resets, faults=m.faults, update_count=m.updates,
                       attempted=d in ('initialized', 'integrated', 'pair_or_dt'))
        if not record['attempted']:
            continue
        if d == 'pair_or_dt':
            picked = [select(candidates[j], source(r), h['match_tolerance_us'])
                      for j in ((F, Q) if k == V else (T,))]
            check(not record['integrated'], '失败积分')
            if record['computed']:
                check(prev and not h['min_dt_us'] <= source(r)-source(prev[0]) <= h['max_dt_us']
                      and record['eso_status'] == 5, '未证明的数值失败')
        else:
            picked, prev, dt = r['_pair']
            compare_fields(record, computed=True, eso_status=int(bool(dt)), integrated=bool(dt))
            values = [source(r), int(not prev), *vector(r),
                      *(vector(picked[1]) if k == V else [1, 0, 0, 0]), *vector(picked[0])]
            groups[k].append((r, picked, prev, dt, values))
        cols = [r, *picked] + [None]*(2-len(picked)) + list(prev or [])
        cols += [None]*(6-len(cols))
        compare_fields(record, samples=list(map(sample, cols)))
        record['source_seq'] = r['source_seq'] = [x['seq'] if x else 0 for x in cols]
        check(all(not x or x['seq'] <= i for x in cols), '非因果引用')
    check(all(any(r['topic'] == k for r in rows) for k in TOPICS), '缺流')
    check(m.updates == next(r['eso_update_count'] for r in reversed(rows) if r['topic'] == H),
          '尾计数不闭合')
    return groups, clears


def numeric(groups, h, out):
    engine = Engine(out, D0)
    details, summary = [], {}
    for k, ch in ((V, 'position'), (W, 'attitude')):
        group = groups[k]
        check(group and not group[0][3], '缺初始化')
        py, cpp = calculate(engine, h=h, ch=ch, rows=[x[-1] for x in group])
        check(close(py, cpp), '双实现复算不一致')
        for j, (r, picked, prev, dt, _) in enumerate(group):
            for ref in (py, cpp):
                check(check_trace(r, ref[j], ref[j-1], picked, prev, dt) == 'PASS',
                      f"逐拍矛盾 seq={r['seq']}")
            obs = np.array(r['known'] + r['innovation'] + r['disturbance'] + r['h_after'])
            details.append(dict(seq=r['seq'], channel=ch, source_seq=r['source_seq'],
                                dt_us=dt, integrated=bool(dt), count=r['update_count'],
                                cpp_python=np.max(abs(cpp[j]-py[j])),
                                node_cpp=np.max(abs(obs-cpp[j])), node_python=np.max(abs(obs-py[j]))))
        integrated = sum(bool(x[3]) for x in group)
        check(integrated >= C['min_integrations_per_channel'], '积分不足')
        summary[ch] = dict(initialized=len(group)-integrated, integrated=integrated)
    details.sort(key=lambda x: x['seq'])
    check(sum(v['integrated'] for v in summary.values()) == details[-1]['count'], '更新数不闭合')
    tab(out/'comparison.csv', details)
    summary['max_abs'] = {k: max(float(r[k]) for r in details)
                          for k in ('cpp_python', 'node_cpp', 'node_python')}
    return summary


def run(raw, out, report, scenario):
    out.mkdir(parents=True, exist_ok=False)
    info, h, rows = read_session(raw)
    life = lifecycle(raw, info, rows)
    groups, clears = verify_path(rows, h, info['initial_mode'])
    if scenario == 'normal':
        check(len(clears) == 1 and clears[0]['reason'] == 'mode', '正常窗意外清空')
        for group in groups.values():
            check(group[-1][0]['steady_us'] - group[0][0]['steady_us'] >= C['min_window_s']*1e6,
                  '正常窗过短')
    else:
        check({'mode','gate','epoch','observation_failed','held_expired'} <=
              {r['reason'] for r in clears}, '缺清空反例')
        check(any(r.get('eso_status') == 5 for r in rows) and
              sum(r.get('accepted_request') is False for r in rows) == 7, '故障未触发')
    summary = numeric(groups, h, out)
    tab(out/'clears.csv', clears)
    tab(out/'events.csv', rows)
    evidence = dict(**info, **life, same_process=True, domain='agent_us',
                    binary_sha256=load(raw/'summary.json')['sha256']['d41_synthetic_only'],
                    sha256={p.name:sha(p) for p in [out/'events.csv', *raw.glob('*')] if p.is_file()})
    save(out/'evidence.json', evidence)
    cmd = [sys.executable, '-B', '-m', 'tools.m9_d4', 'run', '--input', out/'events.csv',
           '--profile', raw/'synthetic.yaml', '--evidence', out/'evidence.json', '--out', report]
    result = subprocess.run(cmd)
    check(result.returncode == 3, f'D4 返回 {result.returncode}')
    d = load(report/'summary.json')
    v = load(report/'verdict.json')
    checks = {r['check_id']:r['verdict'] for r in v['checks']}
    check(not d['guard_mismatch'] and not d['status_trace_mismatch'] and not d['guard_oracle']['difference']
          and d['proven_integrations'] == d['last_count'] == rows[-1]['update_count']
          and not d['unverified_integrations'] and not d['pair_differences']
          and v['readonly_safety'] == 'PASS' and 'FAIL' not in checks.values(), 'D4 交叉失败')
    if scenario == 'normal':
        check(d['evidence'] == 'L3' and all(checks[key]=='PASS' for key in
              'A1 A2 B1 B2 C1 C2 D1 E1 F1 F2 G2'.split()), '正常会话未达 L3')
    else:
        check(d['nonfinite'] > 0 and d['evidence'] != 'L3', '异常会话禁止升级')
    intervals = np.array([r['shadow_status_interval_ns'] for r in rows if r['topic']==H])[1:]
    duration = (rows[-1]['steady_us']-rows[0]['steady_us'])/1e6
    summary.update(**info, scenario=scenario, duration_s=duration, bytes_per_s=info['bytes']/duration,
                   jitter_abs_us=np.percentile(abs(intervals-20000000)/1000, [50,95,99,100]),
                   decisions=Counter(r['decision'] for r in rows),
                   clears=Counter(r['reason'] for r in clears), checks=checks,
                   evidence=d['evidence'], visible=d['visible_distinct'], unmatched=d['unmatched'],
                   proven=d['proven_integrations'], nonfinite=d['nonfinite'], d4_exit=result.returncode,
                   hardware_acceptance=v['hardware_acceptance'], calibration_status=v['calibration_status'])
    save(out/'verification.json', summary)
    print(info['session'], d['evidence'], d['proven_integrations'], summary['max_abs'])


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    for name in ('raw','out','report'):
        parser.add_argument(name, type=Path)
    parser.add_argument('scenario', choices=('normal','faults'))
    run(**vars(parser.parse_args()))
