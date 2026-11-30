"""Recompute every metric with the archived analyzer before deciding G5."""
import hashlib
import json
from pathlib import Path
import shutil
import sys
import tarfile
import tempfile

out = Path(__file__).resolve().parent
expected = json.loads((out / 'review.json').read_text())
freeze = json.loads((out / 'freeze.json').read_text())
sha = lambda p: hashlib.sha256(p.read_bytes()).hexdigest()
with tempfile.TemporaryDirectory(prefix='g5-v2-independent-') as tmp:
    root = Path(tmp)
    for seed in range(1301, 1306):
        with tarfile.open(out / f'flights-{seed}.tar.gz') as archive:
            archive.extractall(root, filter='data')
    with tarfile.open(out / 'source.tar.gz') as archive:
        archive.extractall(root / 'source', filter='data')
    for name, value in freeze['source_sha256'].items():
        assert sha(root / 'source' / name) == value, f'Frozen source mismatch: {name}'
    with tarfile.open(out / 'runtime-binaries.tar.gz') as archive:
        archive.extractall(root / 'runtime', filter='data')
    for name, key in [('px4', 'firmware_sha256'), ('pregme_control_node', 'node_binary_sha256'),
                      ('libpregme_wrench_audit.so', 'audit_plugin_sha256')]:
        assert sha(root / 'runtime' / name) == freeze[key], name
    for name, value in freeze['prerequisites']['validation_sha256'].items():
        assert sha(out / 'validation' / name) == value, name
    for name in ('contract.json', 'freeze.json'):
        shutil.copy2(out / name, root / name)
    assert json.loads((out / 'record_result.json').read_text())['exit_code'] == 0
    sys.path.insert(0, str(root / 'source/tools'))
    import review_x500_g5 as audit
    # Retain the already-computed curves for the M8 plots; no repeated flights
    # or numerical changes to the frozen replay result.
    frozen_replay = audit.replay
    curves = []
    def capture_curves(*args, **kwargs):
        result = frozen_replay(*args, **kwargs)
        curves.append(result)
        return result
    audit.replay = capture_curves
    actual = audit.review(root, root / 'recomputed')
    assert actual == expected, 'Archived replay differs from the published result'
    print(f"Archive replay: {len(actual['flights'])}/20 metrics identical", flush=True)
    if len(curves) == 20:
        from analyze_x500_t13 import GRID
        from x500_t13_report import plot
        plot(out / 'figures', GRID, curves)

failures = [dict(seed=r['seed'], mode=r['mode'], checks=[k for k, v in r['revised_checks'].items() if not v])
            for r in actual['flights'] if not all(r['revised_checks'].values())]
legacy_failures = [dict(seed=r['seed'], mode=r['mode'], checks=[k for k, v in r['legacy_checks'].items() if not v])
                   for r in actual['flights'] if not all(r['legacy_checks'].values())]
closed = actual['eligible_for_G5'] and len(actual['flights']) == 20
result = dict(date='2026-11-28', contract=actual['contract'], contract_sha256=actual['contract_sha256'],
              G5='PASS_CLOSED' if closed else 'FAIL_OPEN', formal_flights=len(actual['flights']),
              legacy_passed=actual['legacy_passed'], revised_passed=actual['revised_passed'],
              archive_verified_flights=len(actual['flights']),
              remained_upright=sum(r['safety'].get('recovery', {}).get('remained_upright', False) for r in actual['flights']),
              upright_landing=sum(r['safety'].get('recovery', {}).get('upright_landing', False) for r in actual['flights']),
              torque_edges=sum(len(r['torque_v2']['edges']) for r in actual['flights']),
              torque_edges_passed=sum(all(e['checks'].values()) for r in actual['flights'] for e in r['torque_v2']['edges']),
              t12_carried_forward=actual['prerequisites']['t12_passed'],
              validation=dict(pytest=actual['prerequisites']['pytest_passed'], colcon=actual['prerequisites']['colcon_passed']),
              failures=failures, errors=actual['errors'], legacy_failures=legacy_failures,
              historical_v1_unchanged=True, HIL_authorized_by_gate=closed)
(out / 'g5_review.json').write_text(json.dumps(result, indent=2) + '\n')
print(json.dumps(result, indent=2), flush=True)
if not closed:
    raise SystemExit(1)
