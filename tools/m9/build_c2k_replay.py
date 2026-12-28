#!/usr/bin/env python3
"""Instrument a temporary copy of the v1.18 node for deterministic K2 replay.

Use a separate Release colcon tree with the Unix Makefiles generator. The built
ROS packages, original source and their clock/transport code are never edited.
"""
import hashlib
from pathlib import Path
import shlex
import subprocess
import sys

here = Path(__file__).resolve().parent
top = here.parents[1]
install = Path(sys.argv[1]).resolve(strict=True)
work = install.parent
build = work/'build/pregme_control'
cmake = build/'CMakeFiles/pregme_control_node.dir'
source = top/'src/pregme_control/src/pregme_control_node.cpp'
raw = source.read_text()
entry = '\nint main(int argc, char * argv[])'
if raw.count(entry) != 1:
    raise ValueError('Unexpected entry point')
body = raw.split(entry)[0]
for old, new in [
        ('\nprivate:\n', '\nprivate:\n  friend struct Replay;\n'),
        ('std::chrono::duration_cast<std::chrono::nanoseconds>(\n'
         '      std::chrono::steady_clock::now().time_since_epoch()).count()', 'k_mono'),
        ('std::chrono::duration_cast<std::chrono::microseconds>(\n'
         '      std::chrono::system_clock::now().time_since_epoch()).count()', 'k_wall / 1000'),
        ('status_pub_->publish(message);', '/* intercepted in status_message_ */'),
        ('event_pub_->publish(message);', '/* offline */')]:
    if body.count(old) != 1:
        raise ValueError('Unexpected node source: '+old)
    body = body.replace(old, new)
body = body.replace('get_clock()->now().nanoseconds()', 'k_wall')
if '::now()' in body:
    raise ValueError('unhandled host clock')
src = work/'c2k_instrumented.cpp'
src.write_text('#include <cstdint>\nstatic std::int64_t k_mono{}, k_wall{};\n'
               + body + '\n' + (here/'c2k_driver.cpp').read_text())
flags = {k: shlex.split(v) for k, v in (line.split(' = ', 1)
         for line in (cmake/'flags.make').read_text().splitlines() if ' = ' in line)}
if '-DPREGME_V118_READONLY' not in flags['CXX_DEFINES']:
    raise ValueError('Not the v1.18 read-only build')
link = shlex.split((cmake/'link.txt').read_text())
i = link.index('-o')
if link[i+1] != 'pregme_control_node' or not link[i-1].endswith('pregme_control_node.cpp.o'):
    raise ValueError('Unexpected Makefile')
target = work/'c2k_replay'
subprocess.run([link[0], '-std=c++17', '-O1', '-Wall', '-Wextra', *flags['CXX_DEFINES'],
                *flags['CXX_INCLUDES'], str(src), '-o', str(target), *link[i+2:]],
               cwd=build, check=True)
for p in (source, src, target):
    print(hashlib.sha256(p.read_bytes()).hexdigest(), p)
