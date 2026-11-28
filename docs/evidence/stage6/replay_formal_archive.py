"""Reproduce all twenty published verdicts from archives, including any failures."""
import json
from pathlib import Path
import sys
import tarfile
import tempfile

repo=next(p for p in Path(__file__).resolve().parents if (p/'tools/analyze_x500_t13.py').is_file())
sys.path.insert(0,str(repo/'tools'))
from analyze_x500_t13 import replay,paired_blocks

evidence=Path(__file__).resolve().parent
expected=json.loads((evidence/'t13_report/evidence/t13/metrics.json').read_text())
assert {(r['seed'],r['mode']) for r in expected}=={(s,m) for s in range(1301,1306) for m in range(4)}
with tempfile.TemporaryDirectory(prefix='stage6-formal-review-') as temp:
    root=Path(temp)
    for seed in range(1301,1306):
        with tarfile.open(evidence/f't13-{seed}.tar.gz') as tar:tar.extractall(root)
    trials=[replay(root/str(r['seed'])/str(r['mode'])) for r in expected]
    paired_blocks(trials)
    for (actual,_),row in zip(trials,expected):
        assert actual==row,(row['seed'],row['mode'])
        print(row['seed'],row['mode'],'all archived metrics identical',flush=True)
passed=sum(all(r['checks'].values()) for r in expected)
print(f'Archive integrity/reproduction PASS: 20/20 identical; flight acceptance {passed}/20',flush=True)
