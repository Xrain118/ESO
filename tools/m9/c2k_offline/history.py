"""Extract only DDS timestamps from pre-existing, locally verified ULogs. No ROS."""
import csv
from hashlib import sha256
import json
from pathlib import Path
import sys
import zlib

from pyulog import ULog

# Explicit list. No mixed firmware, duplicated stock logs, or logs from new trials.
FILES = (
    'm9-c1-b5b-20261222-192232/11_27_23.ulg',
    'm9-c1-b5d-20261222-201024/12_15_42.ulg',
    'm9-c1-b5e-20261222-203445/cold/12_37_36.ulg',
    'm9-c1-b5e-20261222-203445/hot/12_45_22.ulg',
    'm9-c1-b5f-20261222-205904/run/13_02_19.ulg',
    'm9-c1-b5g-20261223-115627/run/21_53_36.ulg',
    'm9-c1-b5h-20261223-125244/run/05_04_38.ulg',
    'm9-c1-b5i-20261223-134545/run/06_00_23.ulg',
    'm9-c2-c-20261223-155756/07_59_24.ulg',
    'm9-c2-c-20261223-155756/repeat/08_13_45.ulg',
    'm9-c2-e-20261223-165500/08_58_28.ulg',
    'm9-c2-f-20261223-171000/09_42_08.ulg',
    'm9-c2-g-20261223-181200/10_18_38.ulg',
)
FIELDS = ('timestamp', 'remote_timestamp', 'observed_offset', 'estimated_offset',
          'round_trip_time', 'source_protocol')


def extract(root, out):
    meta, samples = [], []
    for name in FILES:
        stem, local = name.split('/', 1)
        p = root/name
        data = p.read_bytes()
        digest = sha256(data).hexdigest()
        base = root/stem
        if name == FILES[0]:
            # Same non-inverted initial and final registers as the historical log reader.
            checksum = zlib.crc32(data, 0xffffffff) ^ 0xffffffff
            lines = (base/'logread.log').read_text().splitlines()
            if checksum != 0xca85abd8 or f'device CRC {hex(checksum)}' not in lines:
                raise ValueError('B5-B transfer CRC')
            verified = 'historical device CRC32 0xca85abd8 only'
        else:
            manifest = base/('checksums.sha256' if stem.startswith('m9-c1') else 'SHA256SUMS.txt')
            matching = [l.split(maxsplit=1) for l in manifest.read_text().splitlines()
                        if l.startswith(digest+' ')]
            if not any(Path(x[1]) == Path(local) for x in matching):
                raise ValueError((manifest, name))
            verified = 'historical '+manifest.name
        u = ULog(str(p), message_name_filter_list=['timesync_status'])
        ds, = u.data_list
        series = ds.data
        fw = u.msg_info_dict['ver_sw']
        params = {k: int(u.initial_parameters[k]) for k in
                  ('SYS_HITL', 'SER_TEL2_BAUD', 'UXRCE_DDS_DOM_ID', 'UXRCE_DDS_CFG', 'UXRCE_DDS_SYNCT')}
        if (fw != '935addf1d6bec6e955b155494a52e7eb4b750eb3' or ds.name != 'timesync_status'
                or ds.multi_id != 0 or set(series['source_protocol']) != {2}):
            raise ValueError('unexpected stream '+name)
        meta.append(dict(file=name, sha256=digest, unique_id=len(meta), verified=verified,
                         firmware=fw, initial=params, samples=len(series['timestamp']),
                         recorded_dropouts=len(u.dropouts)))
        samples.extend((len(meta)-1, i, *(int(series[k][i]) for k in FIELDS))
                       for i in range(len(series['timestamp'])))
    if len(set(f['sha256'] for f in meta)) != len(meta):
        raise ValueError('duplicate logs')
    (out/'history_index.json').write_text(json.dumps(meta, indent=2)+'\n')
    with (out/'history.csv').open('x', newline='') as f:
        w = csv.writer(f, lineterminator='\n')
        w.writerow(('log', 'index', *FIELDS))
        w.writerows(samples)
    print(len(meta), 'ULogs', len(samples), 'DDS timing observations. Historical context only.')


if __name__ == '__main__':
    extract(*map(Path, sys.argv[1:]))
