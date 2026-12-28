#!/usr/bin/env python3
"""Run the target build's generated CDR writers on host, then decode with ROS 2."""
import argparse
import base64
from hashlib import sha256
import json
from pathlib import Path
import re
import subprocess
import sys
import tempfile
import zlib

from ament_index_python.packages import get_package_share_directory
from px4_msgs.msg import TimesyncStatus
from rclpy.serialization import deserialize_message
import yaml

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'tools'))
from check_px4_dds_inputs import INPUTS

# Only platform declarations are stubbed. Message layout and serialization
# come from the uORB headers generated for this board.
HOST = """
#pragma once
#include <cstdint>
#include <algorithm>
#define __EXPORT
#define ORB_DECLARE(x)
struct orb_metadata;
namespace math { using std::min; }
inline uint64_t hrt_absolute_time() { return UINT64_MAX; }
"""


def require(condition, name):
    if not condition:
        raise RuntimeError('C1 verification failed: ' + name)


def generate(build, directory):
    code = ['#include <cstdio>']
    body = ['int main() {']
    cases = []
    bridge = (build/'src/modules/uxrce_dds_client/dds_topics.h').read_text()
    installed = Path(get_package_share_directory('px4_msgs'))/'msg'
    schemas = {topic: spec[0] for topic, spec in INPUTS.items()}
    schemas['timesync_status'] = TimesyncStatus
    for topic, cls in schemas.items():
        name = re.sub(r'_v\d+$', '', topic)
        version = getattr(cls, 'MESSAGE_VERSION', 0)
        require(topic == name + (f'_v{version}' if version else ''), topic)
        section = bridge.split('{ ORB_ID(' + name + '),')
        require(len(section) == 2, name)
        writer = section[1].split('}', 1)[0]
        for marker in [f'"/fmu/out/{name}"', f'::{cls.__name__}_"',
                       f'get_message_version<{name}_s>()', f'&ucdr_serialize_{name},']:
            require(marker in writer, marker)
        interval = int(re.search(r'(\d+), // ms', writer)[1])
        path = installed/(cls.__name__+'.msg')
        raw = path.read_bytes()
        source = build.parents[1]/'msg'
        matching = [p for p in [source/path.name, source/'versioned'/path.name] if p.exists()]
        require(len(matching) == 1 and matching[0].read_bytes() == raw, str(path))
        code.append(f'#include <uORB/ucdr/{name}.h>')
        body.append('{ ' + name + '_s m{};')
        if version:
            body.append(f'static_assert({name}_s::MESSAGE_VERSION == {version});')
        # PX4 adjusts only the local timestamp. The remote Unix stamp and
        # signed offsets must survive CDR transport unchanged and at full width.
        overrides = {}
        if cls is TimesyncStatus:
            body.append('static_assert(timesync_status_s::SOURCE_PROTOCOL_DDS == '
                        f'{TimesyncStatus.SOURCE_PROTOCOL_DDS});')
            overrides = dict(source_protocol=TimesyncStatus.SOURCE_PROTOCOL_DDS,
                             remote_timestamp=1_700_000_000_000_123,
                             observed_offset=-1_700_000_000_000_001,
                             estimated_offset=-1_700_000_000_000_002, round_trip_time=1000)
        expected = {}
        for i, (field, typ) in enumerate(cls.get_fields_and_field_types().items(), 1):
            n = re.search(r'\[(\d+)\]', typ)
            for j in range(int(n[1]) if n else 1):
                key = field + (f'[{j}]' if n else '')
                value = overrides.get(field, i + j if typ != 'boolean' else i % 2)
                body.append(f'm.{key} = {value};')
                expected[key] = value + (5000 if field in ('timestamp', 'timestamp_sample') else 0)
        body += ['unsigned char data[512]{}; ucdrBuffer b{}; b.iterator = data;',
                 f'if (!ucdr_serialize_{name}(&m, b, 5000) || b.offset != ucdr_topic_size_{name}()) return 1;',
                 'for (size_t i = 0; i < b.offset; ++i) printf("%02x", data[i]);',
                 'puts(""); }']
        cases.append((topic, cls, expected, interval, sha256(raw).hexdigest()))
    (directory/'uORB').mkdir()
    (directory/'uORB/uORB.h').write_text(HOST)
    (directory/'check.cpp').write_text('\n'.join(code + body + ['}']))
    subprocess.run(['g++', '-std=c++17', '-I.', '-I'+str(build),
                    '-I'+str(build/'src/modules/uxrce_dds_client/include'),
                    'check.cpp', '-o', 'check'], cwd=directory, check=True)
    lines = subprocess.check_output(['./check'], cwd=directory, text=True).splitlines()
    rows = {}
    for (topic, cls, expected, interval, digest), line in zip(cases, lines, strict=True):
        payload = bytes.fromhex(line)
        msg = deserialize_message(b'\x00\x01\x00\x00' + payload, cls)
        for field, value in expected.items():
            parts = field.split('[')
            actual = getattr(msg, parts[0])
            if len(parts) > 1:
                actual = actual[int(parts[1][:-1])]
            require(actual == value, f'{topic}.{field} {actual} != {value}')
        rows[topic] = dict(scalars=len(expected), payload_bytes=len(payload),
                           max_hz=1000/interval, schema_sha256=digest)
    return rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('build', type=Path, help='PX4 build/cuav_fmu-v6x_default')
    args = parser.parse_args()
    build = args.build.resolve()
    fw = (build/'cuav_fmu-v6x_default.px4').read_bytes()
    meta = json.loads(fw)
    image = zlib.decompress(base64.b64decode(meta['image']))
    require(meta['board_id'] == 7001 and meta['git_identity'] == 'v1.18.0', 'target')
    require(len(image) == meta['image_size'] <= meta['image_maxsize'], 'image length')
    require(image == (build/'cuav_fmu-v6x_default.bin').read_bytes(), 'firmware payload')
    cfg = yaml.safe_load((ROOT/'config/px4_v118_readonly.yaml').read_text())
    topics = cfg['pregme_control']['ros__parameters']['topics']
    require(len(topics) == 8 and set(topics.values()) == {'/fmu/out/'+t for t in INPUTS}, 'YAML')
    with tempfile.TemporaryDirectory() as temp:
        rows = generate(build, Path(temp))
    # Keep the original eight-input counts and payload rates comparable.
    auxiliary = {'timesync_status': rows.pop('timesync_status')}
    print(json.dumps(dict(scope='generated CDR writers on host to ROS 2, no hardware',
                          firmware_sha256=sha256(fw).hexdigest(), git=meta['git_hash'],
                          board_id=meta['board_id'], flash_used=len(image),
                          flash_free=meta['image_maxsize']-len(image),
                          total_scalars=sum(r['scalars'] for r in rows.values()),
                          payload_bytes_per_s_at_limits=sum(r['max_hz']*r['payload_bytes']
                                                           for r in rows.values()),
                          inputs=rows, auxiliary=auxiliary, result='PASS'), indent=2))


if __name__ == '__main__':
    main()
