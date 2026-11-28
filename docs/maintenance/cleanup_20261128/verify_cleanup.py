"""Verify a restored example from each storage type and the frozen stage6 index."""
import hashlib
import json
import re
from pathlib import Path
import subprocess
import tempfile

here = Path(__file__).resolve().parent
root = here.parents[2]
manifest = json.loads((here / 'manifest.json').read_text())
results = []
with tempfile.TemporaryDirectory(prefix='pregme-cleanup-verify-') as temp:
    for use_new in (False, True):
        candidates = [e for e in manifest['files'] if ('unique-log-content.tar.gz' in e['archive']) == use_new and e['bytes'] > 0 and e['path'].endswith('.db3')]
        entry = min(candidates, key=lambda e: e['bytes'])
        subprocess.run(['python3', str(here / 'restore_logs.py'), '--prefix', entry['path'], '--destination', temp], check=True)
        data = (Path(temp) / entry['path']).read_bytes()
        assert hashlib.sha256(data).hexdigest() == entry['sha256']
        results.append({'path': entry['path'], 'archive': entry['archive'], 'restored_sha256_identical': True})

stage6 = root / 'docs/evidence/stage6'
index = json.loads((stage6 / 'artifact_index.json').read_text())
for entry in index['files']:
    h = hashlib.sha256()
    p = stage6 / entry['path']
    with p.open('rb') as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b''):
            h.update(chunk)
    assert h.hexdigest() == entry['sha256'] and p.stat().st_size == entry['bytes'], str(p)
for report in (root / 'docs/simulation_gallery.md', here / 'README.md'):
    for target in re.findall(r'\]\(([^)]+)\)', report.read_text()):
        assert (report.parent / target.split('#')[0]).exists(), (str(report), target)
out = {'restore_examples': results, 'stage6_unchanged_artifacts': len(index['files']), 'gallery_and_cleanup_links_valid': True}
(here / 'verification.json').write_text(json.dumps(out, ensure_ascii=False, indent=2) + '\n')
print(json.dumps(out, ensure_ascii=False))
