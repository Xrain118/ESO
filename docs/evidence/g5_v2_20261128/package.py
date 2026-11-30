"""Package the entire attempt, with no selection of individual flights."""
import argparse
import json
from pathlib import Path
import shutil
import tarfile

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('campaign', type=Path)
args = parser.parse_args()
root = args.campaign.resolve()
out = Path(__file__).resolve().parent
for name in ('contract.json', 'freeze.json', 'source.tar.gz', 'record.log', 'record_result.json', 'review.log'):
    shutil.copy2(root / name, out / name)
shutil.copy2(root / 'review/review.json', out / 'review.json')
shutil.copytree(root / 'validation', out / 'validation', dirs_exist_ok=True)
for seed in range(1301, 1306):
    target = out / f'flights-{seed}.tar.gz'
    if target.exists():
        raise FileExistsError(target)
    with tarfile.open(target.with_suffix('.tmp'), 'w:gz') as archive:
        for p in sorted((root / 'flights' / str(seed)).rglob('*')):
            if not p.is_file() or p.is_symlink():
                continue
            rel = p.relative_to(root)
            if 'px4' in rel.parts and p.suffix != '.ulg':
                continue
            archive.add(p, arcname=str(rel), recursive=False)
    target.with_suffix('.tmp').replace(target)
    print(f'Packaged {seed}: all four modes', flush=True)
with tarfile.open(out / 'runtime-binaries.tar.gz', 'w:gz', dereference=True) as archive:
    for p in sorted((root / 'runtime').iterdir()):
        if p.is_symlink() or not p.is_file():
            raise ValueError(f'Runtime is not an independent file: {p}')
        archive.add(p, arcname=p.name, recursive=False)
print('All twenty flights and frozen runtime packaged.', flush=True)
