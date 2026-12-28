"""Inventory the original D3 delivery with project-relative checksums, once."""
import hashlib
import json
import os
from pathlib import Path
import re
from concurrent.futures import ThreadPoolExecutor

O=Path('output/m9-d3')
S=O/'series01'
T=Path('tools/m9_d3')

def sha(path):
    with path.open('rb') as f:
        h=hashlib.sha256()
        for block in iter(lambda:f.read(2**20),b''):
            h.update(block)
        return h.hexdigest()

def load(path):
    return json.loads(path.read_text())

def main():
    manifest=O/'manifest.json'
    sums=O/'SHA256SUMS.txt'
    assert not manifest.exists() and not sums.exists()
    assert sha(O/'baseline/original.sha256')==sha(O/'baseline/after.sha256')
    assert sha(O/'build01/d3.so')==sha(O/'rebuild/d3.so')
    for part in ['before','after']:
        assert '94 passed' in (O/f'regression-{part}/tests.txt').read_text()
    for file,expected in load(S/'freeze.json')['sources'].items():
        assert sha(T/file)==expected
    assert sha(Path('docs/m9_d3_experiment_contract.md'))==load(S/'freeze.json')['contract']
    for md in [Path('docs/m9_d3_simulation_report.md'),T/'README.md']:
        for link in re.findall(r'\]\(([^)]+)\)',md.read_text()):
            p=md.parent/link
            assert p.exists() or p.resolve()==manifest.resolve(),p
    inventory=[*O.rglob('*'),*T.rglob('*'),*Path('docs').glob('m9_d3*.md')]
    paths=sorted(p for p in inventory if not p.is_symlink() and p.is_file())
    assert all('\n' not in str(p) and chr(92) not in str(p) for p in paths)
    with ThreadPoolExecutor(8) as pool:
        files=dict(zip(map(str,paths),pool.map(sha,paths)))
    metadata=dict(identity='synthetic_test_only',real_calibration='INCOMPLETE',
        report='docs/m9_d3_simulation_report.md',contract_sha256=load(S/'freeze.json')['contract'],
        repository='a74384fab908635cebf168765cf49620a139f316',
        d0='c67955ef4fae35e909608113d8edeaacb18e23c7',
        baseline='baseline/original.sha256',primary_run='series01',
        stages={phase:load(S/phase/'finished.json') for phase in ('smoke','pilot','standard','formal','review')},
        figures='series01/figures/index.html',analysis='series01/analysis01',
        independent='series01/audit01/independent.json',replication='repeat.log',
        regression=[94,94],full_hardware_node=False,
        scope='Project-relative regular files, excluding manifest and checksum list. Pytest symlinks recorded separately.',
        links={str(p):os.readlink(p) for p in inventory if p.is_symlink()},files=files)
    with manifest.open('x') as f:
        json.dump(metadata,f,ensure_ascii=False,indent=2)
    files[str(manifest)]=sha(manifest)
    with sums.open('x') as f:
        for name,digest in files.items():
            f.write(f'{digest}  {name}\n')
    print(len(files),'checksums')

if __name__=='__main__':
    main()
