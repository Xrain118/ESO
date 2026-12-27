"""Read D41LE001 in commit order. Never synthesize internal observations."""
import csv
import hashlib
import json
import struct
from pathlib import Path

from tools.calibration.common import check, load, sha
from tools.m9_d4.contract import TOPICS, PIN, H, V, W, F, T, Q, Y, hardware, profile

SPEC = Path(__file__).with_name('contract.json')
check(sha(SPEC) == '8662acfc9fd4656613c104282003ba01d8ec5d335d422ff4c399b9a4af65e7a0', '合同变动')
C = load(SPEC)
check(PIN == C['d4_sha256'] and list(TOPICS) == C['topics'][:-1], 'D4 版本')
LAYOUT = 'a704c3d5d66a826afdfb9ff988ce6f00148f1641dedb1ad6cfe90fe4b8ce7cc2'
HEADER = struct.Struct('<8s16s19s15s64s64sBI')
FOOT = struct.Struct('<8s4Q32s')
META = struct.Struct('<6Q3q7I4B5?')
KEYS = """seq epoch clear_id high_us epoch_floor_us floor_us steady_us wall_us request
gate_mask gate_flags reset_latch resets faults update_count history stream mode action
clear_code trusted gated running attempted request_present""".split()


def envelope(data, pressure=False):
    check(len(data) >= HEADER.size + FOOT.size, '截断')
    magic, sid, scope, clock, digest, layout, mode, pid = HEADER.unpack_from(data)
    check(magic.decode() == C['wire'] and any(sid) and scope.decode() == C['scope']
          and clock == b'steady+agent_us' and mode in (0, 1) and pid > 0, '头部')
    check(pressure or layout.decode() == LAYOUT, '消息版本')
    end, total, written, lost, peak, tag = FOOT.unpack_from(data, len(data) - FOOT.size)
    check(end == b'D41END01' and hashlib.sha256(data[:-32]).digest() == tag, '尾部或摘要')
    check(total == written + lost and written and 0 < peak <= min(written, C['capacity']), '数量')
    check(pressure or not lost, f'丢失 {lost}')
    return dict(session=sid.hex(), identity=scope.decode(), pid=pid, initial_mode=mode,
                profile_digest=digest.decode(), last_seq=total, written=written, lost=lost,
                peak=peak, bytes=len(data))


def frames(data, count):
    offset = HEADER.size
    for seq in range(1, count + 1):
        n, = struct.unpack_from('<I', data, offset)
        end = offset + 4 + n
        check(META.size <= n <= 2048 and end <= len(data) - FOOT.size, '帧长度')
        frame = data[offset + 4:end]
        check(struct.unpack_from('<Q', frame)[0] == seq, f'序号 {seq}')
        yield offset, frame
        offset = end
    check(offset == len(data) - FOOT.size, '多余帧')


def decode(frame, layout):
    r = dict(zip(KEYS, META.unpack_from(frame), strict=True))
    i = r.pop('stream')
    check(i < len(C['topics']) and r['mode'] in (0, 1), '模式或通道')
    k = r['topic'] = C['topics'][i]
    decision = C['decisions'][r.pop('action')]
    r['decision'] = decision
    r['history_clear'] = bool(r['clear_code'])
    check(r['clear_code'] < len(C['clear']), '清空类别')
    offset = META.size

    def read(fmt):
        nonlocal offset
        s = struct.Struct('<' + fmt)
        values = s.unpack_from(frame, offset)
        offset += s.size
        return values[0] if len(values) == 1 else list(values)

    if r['attempted']:
        check(k in (V, W), '观测通道')
        samples = [read('Q3q') for _ in range(6)]
        r['samples'] = samples
        for name in ('known', 'held_known', 'h_before', 'h_after', 'innovation', 'disturbance'):
            r[name] = read('3d')
        r['dt_s'], r['eso_status'], r['computed'], r['integrated'] = read('dB??')
        if not samples[3][0]:
            r['held_known'], r['h_before'] = [], []
        if not r['computed']:
            for key in ('known', 'h_after', 'innovation', 'disturbance', 'dt_s', 'eso_status'):
                del r[key]
        r['used_us'] = [s[0] for s in samples[1:3] if s[0]]
        r['held_us'] = [s[0] for s in samples[3:] if s[0]]
        r['wall_remaining_us'] = [t + limit - r['wall_us'] for t, _, _, limit in samples if t]
        r['steady_remaining_us'] = [b + cap - r['steady_us'] for t, b, cap, _ in samples if t]
        r['budget_us'] = list(map(min, r['wall_remaining_us'], r['steady_remaining_us']))
    if k == 'mode':
        r['timestamp'] = r['wall_us']  # local event only, no PX4 stamp
        r['accepted_request'] = decision == 'mode'
        r['decision'] = 'mode'
    else:
        for name, fmt in layout[i]['fields'].items():
            check(name not in r, '字段冲突 ' + name)
            r[name] = read(str(read('I')) + 's').decode() if fmt == 's' else read(fmt)
    if k == Y and decision == 'sync_rejected':
        # D4 can distinguish this injected RTT failure from other rejected witnesses.
        if r['source_protocol'] == 2 and r['round_trip_time'] >= 10000:
            r['decision'] = 'RTT'
    check(offset == len(frame), '帧尾')
    return r


def read_session(raw):
    data = (raw / 'events.bin').read_bytes()
    info = envelope(data)
    check(sha(raw / 'layout.json') == LAYOUT, '字段布局')
    layout = load(raw / 'layout.json')
    params = profile.read(raw / 'synthetic.yaml')
    h = hardware(params)
    check(info['initial_mode'] == params['mode'] and h['identity'] == C['scope']
          and h['parameter_set_sha256'] == info['profile_digest'], '配置或身份冲突')
    rows = []
    for offset, frame in frames(data, info['written']):
        r = decode(frame, layout)
        r.update(session=info['session'], raw_offset=offset)
        rows.append(r)
    return info, h, rows


def lifecycle(raw, info, rows):
    with (raw / 'life.csv').open() as fp:
        start, *events, end = csv.reader(fp, strict=True)
    check(start[:2] == ['start', str(info['pid'])] and end[:2] == ['end', str(len(events))],
          '生命周期首尾')
    stamps = [r['wall_us'] for r in rows if r['topic'] == H]
    check(stamps and len(events) == len(stamps) + 2, '写端覆盖')
    first, last = int(start[2]), int(end[2])
    check(first <= rows[0]['wall_us'] <= rows[-1]['wall_us'] <= last, '进程时间')
    writers = []
    previous = first
    for j, (n, time, action, node, topic, result, gid) in enumerate(events):
        expected = 'create' if not j else 'destroy' if j == len(events)-1 else 'publish'
        check(action == expected and topic == '/eso/pregme/status' and result == '0', '写端或发送错误')
        check(int(n) == j+1 and gid == events[0][-1] and int(gid, 16) and
              previous <= int(time) <= last, '写端序号或标识')
        if action == 'publish':
            check(stamps[j-1] <= int(time) < (stamps[j] if j < len(stamps) else last), '发送时序')
        else:
            check(node == '/pregme_control', '节点身份')
        writers.append(dict(publisher='eso', event=action, topic=topic, gid=gid, node=events[0][3],
                            pid=info['pid'], wall_us=int(time), result=int(result)))
        previous = int(time)
    summary = load(raw / 'summary.json')
    graph = load(raw / 'graph.json')
    check(summary['status_sent'] == len(stamps) and not summary['commands'] and
          not summary['control_publishers'] and len(graph) == summary['graph_checks'] > 1
          and all(not pubs and not commands for _, pubs, commands in graph), '图或命令')
    check(summary['profile_sha256'] == info['profile_digest'], '摘要不符')
    return dict(process_start_us=first, process_end_us=last, lifecycle_complete=True, publishers=writers)
