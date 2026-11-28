"""Restore regular files from the deduplicated log inventory; never restores external symlinks."""
import argparse
from collections import defaultdict
import hashlib
import json
import os
from pathlib import Path
import shutil
import tarfile
import tempfile

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--prefix', required=True, help='Original path, e.g. log/stage6_20261128_final/t13')
    parser.add_argument('--destination', required=True, type=Path, help='Restore under this directory, preserving original log/... paths')
    args = parser.parse_args()
    here = Path(__file__).resolve().parent
    root = here.parents[2]
    manifest = json.loads((here / 'manifest.json').read_text())
    selected = [e for e in manifest['files'] if e['path'] == args.prefix or e['path'].startswith(args.prefix.rstrip('/') + '/')]
    if not selected:
        parser.error('No files matched the prefix')
    destination = args.destination.resolve()
    grouped = defaultdict(lambda: defaultdict(list))
    for e in selected:
        target = destination / e['path']
        if not target.resolve().is_relative_to(destination) or target.exists() or target.is_symlink():
            parser.error(f'Unsafe or existing target: {target}')
        grouped[e['archive']][e['member']].append(e)
    restored = 0
    for archive, wanted in grouped.items():
        with tarfile.open(root / archive, 'r|gz') as tf:
            for member in tf:
                if member.name not in wanted or not member.isfile():
                    continue
                rows = wanted[member.name]
                with tempfile.TemporaryFile() as spool:
                    h = hashlib.sha256()
                    stream = tf.extractfile(member)
                    for chunk in iter(lambda: stream.read(1024 * 1024), b''):
                        h.update(chunk)
                        spool.write(chunk)
                    assert all(e['sha256'] == h.hexdigest() for e in rows), member.name
                    for e in rows:
                        target = destination / e['path']
                        target.parent.mkdir(parents=True, exist_ok=True)
                        spool.seek(0)
                        with target.open('xb') as output:
                            shutil.copyfileobj(spool, output)
                        os.chmod(target, e['mode'])
                        os.utime(target, ns=(e['mtime_ns'], e['mtime_ns']))
                        restored += 1
                del wanted[member.name]
                if not wanted:
                    break
        assert not wanted, f'Missing archive members: {list(wanted)}'
    print(f'Restored and SHA-256 verified {restored} files under {destination}')

if __name__ == '__main__':
    main()
