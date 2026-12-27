"""Verify passive additions and protect the original D0 implementation."""
from pathlib import Path
import hashlib
import json
import re
import subprocess

root = Path(__file__).resolve().parents[2]
spec = json.loads(Path(__file__).with_name('contract.json').read_bytes())
base = spec['d0']


def git(*args):
    return subprocess.check_output(['git', *args], cwd=root)


for path in ('src/pregme_core', 'src/eso_interfaces', 'src/eso_bringup', 'config'):
    git('diff', '--exit-code', base, '--', path)
    print(path, 'unchanged')
files = ['src/hardware_shadow.cpp', 'include/pregme_control/hardware_observer.hpp',
         'include/pregme_control/source_time_guard.hpp']
for name in files:
    rel = 'src/pregme_control/' + name
    original = git('show', base + ':' + rel)
    data = (root / rel).read_bytes()
    if name.endswith('source_time_guard.hpp'):
        # The const getter block is followed by one added empty separator.
        data = data.replace(b'#endif\n\n  void reset()', b'#endif\n  void reset()')
    stripped = re.sub(rb'#ifdef PREGME_D41_TRACE\n.*?#endif\n', b'', data, flags=re.S)
    if stripped != original:
        raise ValueError('unprotected modification: ' + rel)
    print(rel, 'D0 without trace blocks', hashlib.sha256(stripped).hexdigest())
