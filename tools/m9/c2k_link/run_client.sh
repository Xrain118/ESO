#!/usr/bin/env bash
# Compile the archived lab against its original dependencies. No live path.
set -eo pipefail
umask 077
test "$#" = 3
here=$(cd "$(dirname "$0")" && pwd)
src=$(realpath -e "$1")
data=$(realpath -e "$2/exchanges.csv")
out=$(realpath -m "$3")
mkdir "$out"
cd "$out"
mkdir driver
python3 -IB - "$here" <<'PY'
from pathlib import Path
import sys
here = Path(sys.argv[1])
original = here.parent/'c2k_offline'
src = (original/'transport.cpp').read_text().split('int main() {')[0]
assert src.count('l.payloads.push_back(size);') == 1 and 'uxr_write_framed_msg' in src
src = src.replace('struct Lab {', 'struct Lab {\n  std::vector<uint8_t> request;')
src = src.replace('l.payloads.push_back(size);',
                  'l.request.assign(bytes,bytes+size);\n    l.payloads.push_back(size);')
Path('driver/transport.cpp').write_text(src+(here/'client_main.inc').read_text())
script = (original/'transport_build.sh').read_text()
check = "assert len(points)==30 and points[27]['order']=='16924'"
assert script.count(check) == 1 and 'unshare' in (original/'run_transport.sh').read_text()
script = script.replace(check, "assert len(points)==151 and points[4]['order']=='2817'")
script = script.replace('./experiment < points.txt > transport.csv',
                        './experiment < points.txt > transport.csv 2> path.log')
Path('driver/transport_build.sh').write_text(script)
PY
exec env -i PATH=/usr/sbin:/usr/bin:/sbin:/bin LANG=C.UTF-8 HOME="$out" \
  PARENT_NET="$(readlink /proc/self/ns/net)" PARENT_IPC="$(readlink /proc/self/ns/ipc)" \
  PARENT_SHM="$(stat -c %d /dev/shm)" unshare -Urnmi bash --noprofile --norc -ec '
    mount --make-rprivate /
    mount -t tmpfs -o nodev,nosuid,size=64M tmpfs /dev/shm
    ip link set lo up
    bash "$1/transport_build.sh" "$1" "$2" "$3" > /dev/null
    cat path.log
  ' isolated "$out/driver" "$src" "$data"
