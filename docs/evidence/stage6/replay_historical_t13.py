"""The new causal-timeout classification must not change any historical verdict."""
import json
from pathlib import Path
import sys
import tarfile
import tempfile

repo=next(p for p in Path(__file__).resolve().parents if (p/'tools/analyze_x500_t13.py').is_file())
sys.path.insert(0,str(repo/'tools'))
from analyze_x500_t13 import replay,paired_blocks

expected=json.loads((repo/'docs/evidence/t13/metrics.json').read_text())
with tempfile.TemporaryDirectory(prefix='stage6-history-t13-') as temp:
    root=Path(temp)
    for seed in range(1301,1306):
        with tarfile.open(repo/f'docs/evidence/t13/x500-{seed}.tar.gz') as tar:
            tar.extractall(root)
    trials=[]
    for row in expected:
        s,c=replay(root/str(row['seed'])/str(row['mode']))
        trials.append((s,c))
    paired_blocks(trials)
    for (s,_),old in zip(trials,expected):
        assert s['checks']==old['checks'],(s['seed'],s['mode'])
        print(s['seed'],s['mode'],'verdict identical',flush=True)
    failures=[(s['seed'],s['mode'],k) for s,_ in trials for k,v in s['checks'].items() if not v]
    assert set(failures)=={(1303,3,'remained_upright'),(1303,3,'upright_landing'),
                          (1304,0,'remained_upright'),(1304,3,'remained_upright')}
    print('Historical T13: 20/20 verdicts identical; original three failed flights preserved',flush=True)
