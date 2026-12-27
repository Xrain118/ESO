#!/usr/bin/env bash
set -eo pipefail
test "$#" = 3
here=$1; input=$2; exchanges=$3
python3 -IB - <<'END'
import os, json, socket
from pathlib import Path
names = [name for _, name in socket.if_nameindex()]
current = dict(net=os.readlink('/proc/self/ns/net'), ipc=os.readlink('/proc/self/ns/ipc'),
               shm=str(os.stat('/dev/shm').st_dev))
parent = {k: os.environ['PARENT_'+k.upper()] for k in current}
if names != ['lo'] or any(current[k] == parent[k] for k in current) or os.geteuid() != 0:
    raise SystemExit('use run_transport.sh inside private namespaces')
with Path('isolation.json').open('x') as dest:
    json.dump(dict(interfaces=names, current=current, parent=parent), dest, indent=2)
END
x="$input/vendor/client"
c="$input/vendor/cdr"
cmp "$x/src/c/core/session/session.c" "$input/px4/session.c"
mkdir -p drivers uORB/topics
# Only hrt, uORB publication capture and debug output are substituted in PX4.
cat >drivers/drv_hrt.h <<'EOF'
#pragma once
#include <stdint.h>
#include <time.h>
#ifdef __cplusplus
namespace time_literals {
constexpr uint64_t operator ""_ms(unsigned long long x) {return x*1000ULL;}
}
extern "C"
#endif
uint64_t hrt_absolute_time(void);
#define PX4_DEBUG(...) ((void)0)
EOF
cat >uORB/PublicationMulti.hpp <<'EOF'
#pragma once
#define ORB_ID(name) 0
namespace uORB {
template<class T> struct PublicationMulti {
  explicit PublicationMulti(int) {}
  inline static T latest{};
  inline static unsigned count{};
  void publish(const T & x) {latest = x; ++count;}
};
}
EOF
cat >uORB/topics/timesync_status.h <<'EOF'
#pragma once
struct timesync_status_s {
  static constexpr uint8_t SOURCE_PROTOCOL_UNKNOWN = 0;
  uint64_t timestamp, remote_timestamp;
  int64_t observed_offset, estimated_offset;
  uint32_t round_trip_time;
  uint8_t source_protocol;
};
EOF
python3 -IB - "$input" "$exchanges" <<'PY'
import csv,sys,socket
from pathlib import Path
assert [name for _,name in socket.if_nameindex()] == ['lo']
p = Path(sys.argv[1])
raw = (p/'px4/uxrce_dds_client.cpp').read_text()
body = raw[raw.index('static void on_time('):raw.index('static void on_time_no_sync(')]
assert 'timesync->update(current_time / 1000, agent_receive_timestamp, originate_timestamp)' in body
Path('on_time.inc').write_text(body)
points = list(csv.DictReader(open(sys.argv[2])))
assert len(points)==30 and points[27]['order']=='16924'
Path('points.txt').write_text('\n'.join(' '.join(r[k] for k in
    ('t0','t3','remote','observed','estimated','rtt')) for r in points)+'\n')
PY
flags=(-I. -I"$x/include" -I"$x/src/c" -I"$c/include" -I"$c/src/c" -I"$input/px4" -O2 -ffunction-sections -fdata-sections)
gcc -std=gnu11 -c "$x"/src/c/core/{serialization/*.c,session/*.c,session/stream/*.c} \
  "$x/src/c/util/time.c" "$x/src/c/profile/transport/stream_framing/stream_framing_protocol.c" \
  "$c"/src/c/{*.c,types/*.c} "${flags[@]}"
g++ -std=c++17 -Wl,--gc-sections "${flags[@]}" "$here/transport.cpp" \
  "$input/px4/Timesync.cpp" ./*.o -o experiment
nm -D --undefined-only experiment > imports.txt
if grep -Eq ' (socket|connect|bind|open|open64|ioctl|tcsetattr)@' imports.txt; then exit 3; fi
./experiment < points.txt > transport.csv
cat transport.csv
