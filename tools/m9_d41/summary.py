"""Aggregate only fully verified independent host sessions."""
from pathlib import Path
import sys

from tools.calibration.common import save, load, check, sha
from tools.m9_d4.contract import tab


def summarize(raw, out):
    table, sessions = [], set()
    for mode in ('normal', 'faults'):
        for i in range(1, 4):
            name = mode + str(i)
            folder = out/'check'/name
            v, e = [load(folder/f) for f in ('verification.json', 'evidence.json')]
            s = load(raw/name/'summary.json')
            isolation = load(raw/name/'isolation.json')
            check(isolation['domain'] == 93 and isolation['interfaces'] == ['lo'] and all(
                x != isolation['parent'][key] for key, x in isolation['current'].items()), '隔离证据')
            check(v['session'] == e['session'] and v['session'] not in sessions and
                  v['proven'] == v['position']['integrated'] + v['attitude']['integrated'] and
                  not v['lost'] and v['scenario'] == mode and v['hardware_acceptance'] != 'PASS'
                  and v['calibration_status'] == 'INCOMPLETE', '会话闭合')
            sessions.add(v['session'])
            for key, digest in e['sha256'].items():
                check(sha((folder if key == 'events.csv' else raw/name)/key)==digest, '文件变化 '+key)
            check(e['binary_sha256'] == (raw/name/'binaries.sha256').read_text().split()[0],
                  '二进制摘要')
            table.append(dict(name=name, session=v['session'], evidence=v['evidence'],
                              events=v['written'], peak=v['peak'], lost=v['lost'], visible=v['visible'],
                              position=v['position']['integrated'], attitude=v['attitude']['integrated'],
                              verified=v['proven'], nonfinite=v['nonfinite'], unmatched=v['unmatched'],
                              sent=s['status_sent'], received=s['status_received'], graph=s['graph_checks'],
                              jitter_p99_us=v['jitter_abs_us'][2], bytes_per_s=v['bytes_per_s'],
                              **v['max_abs']))
    tab(out/'sessions.csv', table)
    totals = {k:sum(r[k] for r in table) for k in
              'events lost visible position attitude verified nonfinite unmatched sent received graph'.split()}
    save(out/'totals.json', totals)
    print(totals)


if __name__ == '__main__':
    summarize(*map(Path, sys.argv[1:]))
