"""K1, little-endian header followed by the unmodified serialized ROS message."""
import json
import os
from pathlib import Path
import socket
import struct
from typing import NamedTuple

HEADER = struct.Struct('<Q4q2Q24sII')
TICK, START, END = 16, 17, 18
UNSUPPORTED = 2**64-1


class Event(NamedTuple):
    order: int
    mono: int
    wall: int
    source: int
    received: int
    publication: int
    reception: int
    gid: bytes
    channel: int
    length: int
    payload: bytes


def check(value, why):
    if not value:
        raise ValueError(str(why))


def isolation():
    env = os.environ
    interfaces = [name for _, name in socket.if_nameindex()]
    current = dict(net=os.readlink('/proc/self/ns/net'), ipc=os.readlink('/proc/self/ns/ipc'),
                   shm=str(os.stat('/dev/shm').st_dev))
    parent = {k: env['PARENT_'+k.upper()] for k in current}
    check(env.get('ROS_DOMAIN_ID') == '93' and env.get('ROS_LOCALHOST_ONLY') == '1'
          and env.get('RMW_IMPLEMENTATION') == 'rmw_fastrtps_cpp' and os.geteuid() == 0
          and interfaces == ['lo'] and all(current[k] != parent[k] for k in current),
          'Use run_c2k_offline.sh in private namespaces')
    Path('isolation.json').write_text(json.dumps(dict(domain=93, interfaces=interfaces,
                                                     current=current, parent=parent), indent=2))


def read_events(path):
    with path.open('rb') as f:
        n = last = 0
        while header := f.read(HEADER.size):
            check(len(header) == HEADER.size, 'truncated header')
            fields = HEADER.unpack(header)
            n += 1
            i, length = fields[-2:]
            check(n == fields[0] and last != END and (i == START) == (n == 1), ('order', n))
            check((i < TICK and 4 <= length <= 65536) or
                  (i in (TICK, START, END) and not length), ('channel/size', i, length))
            b = f.read(length)
            check(len(b) == length, 'truncated CDR')
            last = i
            yield Event(*fields, b)
        check(last == END, 'no end record')
