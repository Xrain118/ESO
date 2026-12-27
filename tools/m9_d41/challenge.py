"""Destructive examples use private copies only. No ROS imports."""
import hashlib
import struct
import sys
from pathlib import Path
from tempfile import TemporaryDirectory

from decode import C, HEADER, FOOT, META, envelope, frames, read_session, lifecycle
from verify import verify_path
from tools.calibration.common import check, load, save
from tools.m9_d4.contract import H, V, tab
from tools.m9_d4.observer_replay import calculate, check_trace
from tools.calibration.replay import Engine
from tools.m9_d4.contract import D0


def tests(raw, pressure, dest):
    dest.mkdir(parents=True)
    info, h, rows = read_session(raw)
    data = (raw/'events.bin').read_bytes()
    groups, _ = verify_path(rows, h, info['initial_mode'])
    lifecycle(raw, info, rows)
    results = []

    def reject(name, fn, expected):
        try:
            fn()
        except ValueError as exc:
            check(expected in str(exc), (name, str(exc)))
            results.append(dict(test=name, detected=True, reason=str(exc)))
        else:
            raise AssertionError('漏报 ' + name)

    def alter(offset, fmt, value):
        b = bytearray(data)
        struct.pack_into('<'+fmt, b, offset, value)
        b[-32:] = hashlib.sha256(b[:-32]).digest()
        meta = envelope(b)
        list(frames(b, meta['written']))

    reject('缺尾', lambda: envelope(data[:-FOOT.size]), '摘要')
    reject('截断一字节', lambda: envelope(data[:-1]), '摘要')
    reject('空记录', lambda: envelope(b''), '截断')
    reject('载荷翻转', lambda: envelope(data[:400]+bytes([data[400]^1])+data[401:]), '摘要')
    for name, offset, fmt, value, error in (
        ('错误版本', 0, 'B', 0, '头部'), ('空会话', 8, '16s', bytes(16), '头部'),
        ('未知模式', HEADER.size-5, 'B', 2, '头部'),
        ('错误帧长', HEADER.size, 'I', 4096, '帧长度'),
        ('跳号', HEADER.size+4, 'Q', 2, '序号'),
        ('重复', rows[1]['raw_offset']+4, 'Q', 1, '序号'),
        ('伪造尾计数', len(data)-FOOT.size+8, 'Q', 123, '数量'),
        ('伪造峰值', len(data)-40, 'Q', C['capacity']+1, '数量')):
        reject(name, lambda: alter(offset, fmt, value), error)

    idx = next(i for i, r in enumerate(rows) if r['topic'] == V and r.get('integrated'))
    status = next(i for i, r in enumerate(rows) if r['topic'] == H)
    for key, value in dict(high_us=0, gate_flags=1, gate_mask=0, history=0, mode=0, epoch=0,
                           trusted=False, clear_id=0, clear_code=2, running=False, update_count=0,
                           attempted=False, integrated=False, samples=[], decision='duplicate').items():
        changed = rows[:idx] + [dict(rows[idx], **{key:value})]
        reject('回调 '+key, lambda: verify_path(changed, h, 0), key)
    for key, value in dict(output_enabled=True, offboard_preparing=True,
                           thrust_setpoint_frd=[1,0,0], torque_setpoint_frd=[0,0,1],
                           fixture_id='measured_frd', parameter_set_sha256='0'*64,
                           fixture_watermark='', shadow_status_interval_ns=1).items():
        changed = rows[:status] + [dict(rows[status], **{key:value})]
        reject('状态 '+key, lambda: verify_path(changed, h, 0), key)

    group = groups[V]
    _, cpp = calculate(Engine(dest, D0), h, 'position', [x[-1] for x in group[:2]])
    r, pair, prev, dt, _ = group[1]
    check(check_trace(r, cpp[1], cpp[0], pair, prev, dt) == 'PASS', '阳性对照')
    for key in ('known','held_known','h_before','h_after','innovation','disturbance',
                'used_us','held_us','budget_us','dt_s'):
        val = r[key]
        val = val + .001 if key == 'dt_s' else [val[0]+1, *val[1:]]
        bad = dict(r, **{key:val})
        check(check_trace(bad, cpp[1], cpp[0], pair, prev, dt) == 'FAIL', key)
        results.append(dict(test='逐拍 '+key, detected=True, reason='D4 check_trace FAIL'))
    life = (raw/'life.csv').read_text()
    with TemporaryDirectory(dir=dest) as tmp:
        p = Path(tmp)
        for name, value, why in (
            ('写端缺尾', life.rsplit('end,',1)[0], '首尾'),
            ('写端跨进程', life.replace('start,', 'start,9', 1), '首尾'),
            ('异常控制写端', life.replace('/eso/pregme/status','/fmu/in/forbidden',1), '写端或发送'),
            ('异常返回', life.replace(',0,', ',1,', 1), '写端或发送'),
            ('发送路径变化', life.replace(',publish,',',loaned,',1), '写端或发送')):
            (p/'life.csv').write_text(value)
            reject(name, lambda: lifecycle(p, info, rows), why)
        (p/'layout.json').write_bytes((raw/'layout.json').read_bytes())
        (p/'events.bin').write_bytes(data)
        yaml = (raw/'synthetic.yaml').read_text()
        (p/'synthetic.yaml').write_text(yaml.replace('mass_kg: 1.7','mass_kg: 1.8'))
        reject('P1 质量篡改', lambda: read_session(p), '摘要')
        (p/'layout.json').write_text('[]')
        reject('消息布局篡改', lambda: read_session(p), '布局')
    perf = {}
    for kind in ('paced', 'stall'):
        b = (pressure/(kind+'.bin')).read_bytes()
        meta = envelope(b, pressure=True)
        check(sum(1 for _ in frames(b, meta['written'])) == meta['written'], '写数')
        keys, values = (pressure/(kind+'.txt')).read_text().splitlines()
        m = dict(zip(keys.split(), map(float, values.split()), strict=True))
        perf[kind] = dict(**m, **meta, bytes_per_s=len(b)/m['seconds'])
    check(perf['paced']['hz'] >= C['stress_min_hz'] and perf['paced']['lost']==0
          and perf['paced']['written']==20000, '压力测试')
    check(perf['stall']['lost']==10000-C['capacity'] and
          perf['stall']['peak']==perf['stall']['written']==C['capacity'], '溢出')
    tab(dest/'negative.csv', results)
    save(dest/'pressure.json', perf)
    print(len(results), 'negative cases passed', perf)


if __name__ == '__main__':
    tests(*map(Path, sys.argv[1:]))
