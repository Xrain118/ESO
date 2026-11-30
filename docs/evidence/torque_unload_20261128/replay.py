"""Replay all four instrumented flights without changing historical T13 verdicts."""
import json
from pathlib import Path
import sys
import tarfile
import tempfile

evidence = Path(__file__).resolve().parent
repo = evidence.parents[2]
sys.path.insert(0, str(repo / 'tools'))
from analyze_x500_t13 import replay
from analyze_torque_response import analyze

expected = json.loads((evidence / 'metrics.json').read_text())
with tempfile.TemporaryDirectory(prefix='torque-unload-replay-') as tmp:
    with tarfile.open(evidence / 'flights.tar.gz') as archive:
        archive.extractall(tmp, filter='data')
    for label, saved in expected['measured'].items():
        directory = Path(tmp) / label
        actual = analyze(directory)
        assert actual == saved['diagnosis'], label
        stats, _ = replay(directory)
        assert stats == saved['replay'], label
        assert all(row['physical_load_verified'] for row in actual['edges']), label
        print(label, 'all recorded metrics identical; physics verified', flush=True)
print('Four diagnostic flights verified; frozen G5 decision unchanged.')
