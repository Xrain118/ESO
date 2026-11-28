"""Recheck the published stage-6 T12 archive without any external PX4 tree."""
import json
from pathlib import Path
import sys
import tarfile
import tempfile

repo = next(p for p in Path(__file__).resolve().parents if (p / "tools/analyze_x500_t12.py").is_file())
sys.path.insert(0, str(repo / "tools"))
from analyze_x500_t12 import replay
from analyze_x500_hover import analyze

evidence = Path(__file__).resolve().parent
expected = json.loads((evidence / "t12_metrics.json").read_text())
with tempfile.TemporaryDirectory(prefix="stage6-t12-review-") as temp:
    with tarfile.open(evidence / "t12.tar.gz") as archive:
        archive.extractall(temp)
    for label, row in expected.items():
        case = Path(temp) / label / row["case_directory"]
        result = analyze(case) if label.startswith("hover_") else replay(case, require_recovery=True)
        assert all(row[k] == v for k, v in result.items()), label
        print(label + " PASS: archived metrics identical", flush=True)
print(f"Stage-6 T12 archive PASS: {len(expected)} flights", flush=True)
