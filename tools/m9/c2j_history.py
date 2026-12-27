#!/usr/bin/env python3
"""Evaluate only the C++ source-age predicate on historical H/I samples. No ROS or serial."""
import argparse
from hashlib import sha256
import json
from pathlib import Path
import struct
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
LIMIT = (200000, 200000, 200000, 750000, 250000, 200000, 200000, 200000)
KEY = (5, 5, 5, 4, 4, 4, 5, 5)
CODE = r"""
#include <pregme_control/source_time_guard.hpp>
#include <iostream>
int main() {
  std::uint64_t stamp, pub;
  std::int64_t wall, limit;
  while (std::cin >> stamp >> pub >> wall >> limit) {
    std::cout << pregme_control::SourceTimeGuard::fresh(stamp, pub, wall, limit);
  }
  return std::cin.eof() ? 0 : 1;
}
"""


def read_verified(root, runs):
    hashes = {name: digest for digest, name in
              (line.split(maxsplit=1) for line in (root/'SHA256SUMS.txt').read_text().splitlines())}

    def read(path):
        data = (root/path).read_bytes()
        if sha256(data).hexdigest() != hashes[str(path)]:
            raise ValueError(path)
        return data

    for run in runs:
        meta = json.loads(read(Path(run)/'meta.json'))
        for j, name in enumerate(meta['names'][:8]):
            if not name.isidentifier() or not meta['fmt'][j].startswith('<6QB'):
                raise ValueError(name)
            blob = read(Path(run)/(name+'.bin'))
            fmt = struct.Struct(meta['fmt'][j])
            if fmt.size * meta['counts'][j] != len(blob):
                raise ValueError(run)
            for i, r in enumerate(fmt.iter_unpack(blob)):
                yield (run, name, i, r[KEY[j]], r[4], r[1]//1000, LIMIT[j])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('c2h', type=Path)
    parser.add_argument('c2i', type=Path)
    args = parser.parse_args()
    report = dict(scope='Age/order predicate at observer take only. No DDS sync evidence in H/I.')
    with tempfile.TemporaryDirectory() as tmp:
        binary = Path(tmp)/'age'
        subprocess.run(['g++', '-std=c++17', '-I'+str(ROOT/'src/pregme_control/include'),
                        '-x', 'c++', '-', '-o', str(binary)], input=CODE, text=True, check=True)
        for label, source, runs in (
                ('C2-H', args.c2h, 'agent client flight trace board'),
                ('C2-I', args.c2i, 'boot s1 l1 s2 l2 s3 s4 l3 recover stoptest post')):
            rows = list(read_verified(source, runs.split()))
            data = ''.join(f'{s} {p} {w} {limit}\n' for _, _, _, s, p, w, limit in rows)
            flags = subprocess.check_output([str(binary)], text=True, input=data)
            rejected = []
            stats = {}
            for (run, name, i, stamp, pub, wall, limit), bit in zip(rows, flags, strict=True):
                if bit not in '01':
                    raise ValueError('Bad predicate output')
                m = stats.setdefault(name, dict(count=0, min_us=wall-stamp,
                                               max_us=wall-stamp, limit_us=limit))
                m['count'] += 1
                m['min_us'] = min(m['min_us'], wall-stamp)
                m['max_us'] = max(m['max_us'], wall-stamp)
                if bit == '0':
                    rejected.append(dict(run=run, topic=name, index0=i, age_us=wall-stamp))
            report[label] = dict(samples=len(rows), rejected=rejected, by_topic=stats)
    print(json.dumps(report, indent=2))
    if (report['C2-I']['samples'] != 92175 or report['C2-I']['rejected'] or
            report['C2-H']['samples'] != 43007 or report['C2-H']['rejected'] != [
                dict(run='client', topic='control_allocator_status', index0=504, age_us=6944748)]):
        raise RuntimeError('Unexpected history result')


if __name__ == '__main__':
    main()
