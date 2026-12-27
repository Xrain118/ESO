#!/bin/bash
# File-only audit of a completed batch. A new D4 sandbox is mandatory.
set -eo pipefail
umask 077
here=$(cd "$(dirname "$0")" && pwd)
main="$HOME/ESO-simple-quadcopter"
raw=$(realpath -e "$1")
out=$(realpath -m "$2")
mkdir "$out"
(cd "$main" && sha256sum -c output/m9-d4/baseline/contract.sha256)
mkdir -p "$out/output/m9-d4" "$out/check"
cp -a "$main/tools" "$out/"
cd "$out"
export PYTHONPATH="$out:$main/output/m9-d1/deps" OPENBLAS_NUM_THREADS=1
for name in normal{1..3} faults{1..3}; do
  python3 -B "$here/verify.py" "$raw/$name" "$out/check/$name" \
    "$out/output/m9-d4/$name" "${name%[123]}" 2>&1 | tee "check/$name.log"
  (cd "output/m9-d4/$name" && sha256sum --quiet -c SHA256SUMS.txt)
done
python3 -B "$here/challenge.py" "$raw/normal1" "$raw/pressure" "$out/challenge" | tee challenge.log
python3 -B "$here/summary.py" "$raw" "$out"
