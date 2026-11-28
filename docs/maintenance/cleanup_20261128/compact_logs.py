"""One-time audited cleanup. Run prepare, then commit; never follows symlinks."""
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tarfile

ROOT = Path(__file__).resolve().parents[3]
OUT = Path(__file__).resolve().parent
assert ROOT == Path('/home/ubuntu/ESO-simple-quadcopter')

def digest(stream):
    h = hashlib.sha256()
    for block in iter(lambda: stream.read(1024 * 1024), b''):
        h.update(block)
    return h.hexdigest()

def sha(path):
    with path.open('rb') as stream:
        return digest(stream)

def size(path):
    return int(subprocess.check_output(['du', '-sb', str(path)]).split()[0])

def tracked():
    names = subprocess.check_output(['git', 'ls-files', '-z'], cwd=ROOT).decode().split('\0')
    return {name: sha(ROOT / name) for name in names if name and (ROOT / name).is_file()}

def write(name, value):
    (OUT / name).write_text(json.dumps(value, ensure_ascii=False, indent=2) + '\n')

def prepare():
    assert not (OUT / 'manifest.json').exists()
    before = size(ROOT)
    entries, links = [], []
    for parent, dirs, files in os.walk(ROOT / 'log', followlinks=False):
        for name in dirs + files:
            p = Path(parent) / name
            if p.is_symlink():
                links.append({'path': p.relative_to(ROOT).as_posix(), 'target': os.readlink(p)})
        for name in files:
            p = Path(parent) / name
            if p.is_symlink():
                continue
            assert p.is_file(), str(p)
            st = p.stat()
            entries.append({'path': p.relative_to(ROOT).as_posix(), 'bytes': st.st_size,
                            'sha256': sha(p), 'mode': st.st_mode & 0o777, 'mtime_ns': st.st_mtime_ns})
    print(f'Hashed {len(entries)} log files', flush=True)
    wanted = {e['sha256'] for e in entries}
    sizes = {e['bytes'] for e in entries}
    locations, archives = {}, {}
    for archive in sorted((ROOT / 'docs/evidence').rglob('*.tar.gz')):
        rel = archive.relative_to(ROOT).as_posix()
        archives[rel] = sha(archive)
        with tarfile.open(archive, 'r|gz') as tf:
            for member in tf:
                if member.isfile() and member.size in sizes:
                    value = digest(tf.extractfile(member))
                    if value in wanted:
                        locations.setdefault(value, {'archive': rel, 'member': member.name})
        print(f'Indexed {rel}: {len(locations)} unique log contents covered', flush=True)
    archive = OUT / 'unique-log-content.tar.gz'
    rel = archive.relative_to(ROOT).as_posix()
    new_hashes = set()
    with tarfile.open(archive, 'w:gz', compresslevel=6) as tf:
        for e in entries:
            h = e['sha256']
            if h not in locations:
                member = 'blobs/' + h
                tf.add(ROOT / e['path'], arcname=member, recursive=False)
                locations[h] = {'archive': rel, 'member': member}
                new_hashes.add(h)
            e.update(locations[h])
    verified = set()
    with tarfile.open(archive, 'r|gz') as tf:
        for member in tf:
            assert member.isfile()
            value = digest(tf.extractfile(member))
            assert member.name == 'blobs/' + value
            verified.add(value)
    assert verified == new_hashes
    archives[rel] = sha(archive)
    write('manifest.json', {'date': '2026-11-28', 'before_bytes': before,
        'tracked_sha256': tracked(), 'archives_sha256': archives, 'files': entries,
        'symlinks_not_followed': links, 'new_unique_contents': len(new_hashes),
        'new_archive_bytes': archive.stat().st_size,
        'discardable_directories': {name: size(ROOT / name) for name in ('build', 'install')},
        'note': 'All regular log files preserved byte-for-byte, deduplicated against existing evidence and each other. External symlinks recorded only.'})
    (OUT / 'git-status-before.txt').write_bytes(subprocess.check_output(['git', 'status', '--short'], cwd=ROOT))
    print(f'PREPARED: {len(entries)} paths recoverable; {len(new_hashes)} new blobs, {archive.stat().st_size} compressed bytes', flush=True)

def commit():
    m = json.loads((OUT / 'manifest.json').read_text())
    assert not (OUT / 'result.json').exists()
    assert tracked() == m['tracked_sha256'], 'Tracked files changed'
    for name, h in m['archives_sha256'].items():
        assert sha(ROOT / name) == h, name
    for e in m['files']:
        p = ROOT / e['path']
        assert p.is_file() and not p.is_symlink() and sha(p) == e['sha256'], str(p)
    names = subprocess.check_output(['git', 'ls-files', '--', 'log', 'build', 'install'], cwd=ROOT)
    assert not names, 'Refusing to remove tracked files'
    for name in ('log', 'build', 'install'):
        p = ROOT / name
        assert not p.is_symlink() and p.resolve().parent == ROOT
        shutil.rmtree(p)
        print(f'Removed verified {name}', flush=True)
    caches = []
    for parent, dirs, files in os.walk(ROOT, topdown=True, followlinks=False):
        for name in list(dirs):
            if name in ('__pycache__', '.pytest_cache'):
                p = Path(parent) / name
                if not p.is_symlink():
                    assert p.resolve().is_relative_to(ROOT)
                    caches.append(p.relative_to(ROOT).as_posix())
                    shutil.rmtree(p)
                dirs.remove(name)
    assert tracked() == m['tracked_sha256'], 'Tracked-file integrity failed'
    for name, h in m['archives_sha256'].items():
        assert sha(ROOT / name) == h, name
    after = size(ROOT)
    write('result.json', {'before_bytes': m['before_bytes'], 'after_bytes': after,
        'reclaimed_bytes': m['before_bytes'] - after, 'removed_trees': ['log', 'build', 'install'],
        'removed_caches': caches, 'preserved_log_files': len(m['files']),
        'existing_evidence_archives_unchanged': True, 'tracked_files_unchanged': True})
    print((OUT / 'result.json').read_text(), flush=True)

if __name__ == '__main__':
    {'prepare': prepare, 'commit': commit}[sys.argv[1]]()
