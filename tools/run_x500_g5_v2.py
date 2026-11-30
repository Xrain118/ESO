"""Freeze the v2 contract and run exactly one complete 20-flight campaign."""
import argparse
import json
import os
import re
from pathlib import Path
import shutil
import subprocess
import sys
import tarfile
import time

from record_x500_t13 import ROOT, archived_runtime
from g5_acceptance import CONTRACT_PATH, load_contract
from x500_t13_scenario import digest


def source_hashes():
    return {str(p.relative_to(ROOT)): digest(p) for folder in ('src', 'config', 'tools')
            for p in sorted((ROOT / folder).rglob('*')) if p.is_file()
            and p.suffix in ('.cpp', '.hpp', '.msg', '.yaml', '.py', '.sh', '.txt', '.json')}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('build', type=Path)
    parser.add_argument('root', type=Path)
    parser.add_argument('runtime', type=Path)
    parser.add_argument('audit_plugin', type=Path)
    parser.add_argument('--validation-directory', type=Path, required=True)
    args = parser.parse_args()
    spec = load_contract()
    binaries = archived_runtime(args.runtime)
    root, build = args.root.resolve(), args.build.resolve()
    root.mkdir(parents=True, exist_ok=False)
    runtime = root / 'runtime'
    runtime.mkdir()
    for binary in binaries:
        shutil.copy2(binary, runtime / binary.name)
    shutil.copy2(args.audit_plugin, runtime / 'libpregme_wrench_audit.so')
    shutil.copyfile(CONTRACT_PATH, root / 'contract.json')
    hashes = source_hashes()
    validation = root / 'validation'
    validation.mkdir()
    for name in ('pytest.log', 'colcon_result.log', 'historical.log', 'diagnostic_archive.log'):
        shutil.copy2(args.validation_directory / name, validation / name)
    pytest_log = (validation / 'pytest.log').read_text()
    count = re.search(r'(\d+) passed', pytest_log)
    if (not count or 'failed' in pytest_log or
            '77 tests, 0 errors, 0 failures, 0 skipped' not in (validation / 'colcon_result.log').read_text() or
            '20/20 identical; flight acceptance 19/20' not in (validation / 'historical.log').read_text() or
            'Four diagnostic flights verified' not in (validation / 'diagnostic_archive.log').read_text()):
        raise ValueError('Required preflight validation missing or failed')
    control_comparison = {}
    with tarfile.open(ROOT / 'docs/evidence/stage6/formal_provenance/source.tar.gz') as archive:
        for member in archive:
            if member.isfile() and member.name.startswith(('src/', 'config/')):
                control_comparison[member.name] = archive.extractfile(member).read() == (ROOT / member.name).read_bytes()
    old_g5 = json.loads((ROOT / 'docs/evidence/stage6/g5_review.json').read_text())
    if not control_comparison or not all(control_comparison.values()) or old_g5['t12_passed'] != 18:
        raise ValueError('Cannot carry forward T12: control source changed or prerequisite missing')
    prerequisites = dict(passed=True, pytest_passed=int(count[1]), colcon_passed=77,
                         historical_identical=20, diagnostic_verified=4, t12_passed=18,
                         control_source_comparison=control_comparison,
                         stage6_review_sha256=digest(ROOT / 'docs/evidence/stage6/g5_review.json'),
                         validation_sha256={p.name: digest(p) for p in sorted(validation.iterdir())})
    freeze = dict(contract=spec['id'], contract_sha256=digest(root / 'contract.json'),
                  frozen_unix_ns=time.time_ns(), source_sha256=hashes,
                  node_binary_sha256=digest(runtime / 'pregme_control_node'),
                  firmware_sha256=digest(runtime / 'px4'),
                  audit_plugin_sha256=digest(runtime / 'libpregme_wrench_audit.so'),
                  prerequisites=prerequisites,
                  baseline_commit=subprocess.check_output(['git', 'rev-parse', 'HEAD'], cwd=ROOT, text=True).strip(),
                  px4_head=subprocess.check_output(['git', '-C', build.parent.parent, 'rev-parse', 'HEAD'], text=True).strip(),
                  order=[[seed, mode] for seed in range(1301, 1306) for mode in (3, 0, 1, 2)])
    (root / 'freeze.json').write_text(json.dumps(freeze, indent=2) + '\n')
    with tarfile.open(root / 'source.tar.gz', 'w:gz') as archive:
        for name in hashes:
            archive.add(ROOT / name, arcname=name, recursive=False)
    command = [sys.executable, str(ROOT / 'tools/record_x500_t13.py'), str(build), str(root / 'flights'),
               '--wrench-audit', str(runtime / 'libpregme_wrench_audit.so'),
               '--runtime-binaries', str(runtime), '--acceptance-contract', str(root / 'contract.json')]
    with (root / 'record.log').open('w') as stream:
        recorded = subprocess.run(command, cwd=ROOT, stdout=stream, stderr=subprocess.STDOUT)
    (root / 'record_result.json').write_text(json.dumps(dict(command=command, exit_code=recorded.returncode)) + '\n')
    if recorded.returncode:
        raise SystemExit(recorded.returncode)
    if source_hashes() != hashes:
        raise RuntimeError('Workspace sources changed during campaign; retain data but do not accept it')
    from package_x500_t13 import extract
    for seed, mode in freeze['order']:
        extract(root / 'flights' / str(seed) / str(mode))
    env = os.environ.copy()
    env.update(PYTHONNOUSERSITE='1', OPENBLAS_NUM_THREADS='1')
    with (root / 'review.log').open('w') as stream:
        reviewed = subprocess.run(['/usr/bin/python3', str(ROOT / 'tools/review_x500_g5.py'), str(root), str(root / 'review')],
                                  cwd=ROOT, env=env, stdout=stream, stderr=subprocess.STDOUT)
    print(f'Campaign complete; review exit {reviewed.returncode}. Evidence: {root}', flush=True)
    raise SystemExit(reviewed.returncode)


if __name__ == '__main__':
    main()
