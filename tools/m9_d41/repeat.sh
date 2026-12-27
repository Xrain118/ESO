#!/bin/bash
# New batch only. No ROS processes outside d0_isolate.sh.
set -eo pipefail
umask 077
here=$(cd "$(dirname "$0")" && pwd)
cd "$here/../.."
run=$(mktemp -d "$HOME/m9-d41-repeat.XXXXXXXX")
echo "$run"
python3 -B "$here/protect.py" | tee "$run/protected.log"
bash "$here/build.sh" "$run/build" 2>&1 | tee "$run/build.log"
for name in disabled normal1 faults1 normal2 faults2 normal3 faults3; do
  bash "$here/replay.sh" "$run/build" "$run/$name" "${name%[123]}" 2>&1 | tee "$run/$name.log"
done
mkdir "$run/pressure"
bench="$run/build/build/pregme_control/d41_pressure"
for name in paced stall; do
  "$bench" "$run/pressure/$name.bin" "$name" > "$run/pressure/$name.txt"
done
df -B1 "$run" > "$run/pressure/disk.txt"
bash "$here/recheck.sh" "$run" "$run/audit"
(cd "$run" && find . -type f ! -path ./SHA256SUMS.txt -print0 | sort -z | xargs -0 sha256sum > SHA256SUMS.txt)
