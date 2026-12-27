#!/usr/bin/env bash
# Host-only. Run the archived build and original C2-J isolated regression.
set -eo pipefail
umask 077
test "$#" = 3
E="$(realpath -e "$1")"
input=$(realpath -e "$2")
B="$(realpath -m "$3")"
export E B
mkdir "$B"
cd "$E"
test "$(sha256sum src/pregme_control/src/pregme_control_node.cpp | cut -d' ' -f1)" = e43faa9aa26d6738c1ee00ee7199b16566be4d5419195f9fd0056fcd1268ec30
test "$(sha256sum src/pregme_control/include/pregme_control/source_time_guard.hpp | cut -d' ' -f1)" = edae9a38683b140dca1f5f3a47e4f4dc06ca8a0972a19ee3326b55d27a66f9ee
bash "$E/build.sh" v118
install="$B/v118/install"
python3 -B tools/m9/build_c2k_replay.py "$install"
test "$(sha256sum "$B/v118/c2k_instrumented.cpp" | cut -d' ' -f1)" = e2210485fc716c12e72b06405c05c05c94969be8d3b449b8ba37b6ed6f18ce8c
for n in 1 2 3; do
  echo "C2-J control $n"
  bash tools/m9/run_c2i_offline.sh "$install" "$input/c2j-history.json" "$B/control$n" --c2j >"$B/control$n.log" 2>&1
done
python3 -B tools/m9/c2j_audit.py "$input/baseline_J" "$B/control1" "$B/control2" "$B/control3" >"$B/comparison.json"
python3 -B - "$B/comparison.json" <<'PY'
import json,sys
for r in json.load(open(sys.argv[1]))['repaired']:
    count = r['cold_frames']+sum(case['frames'] for case in r['shots'].values())
    print('false valid', r['false_valid'], '/', count, 'fresh', r['fresh_controls'])
    if r['false_valid'] or count != 102 or r['fresh_controls'] < 110:
        raise ValueError('inspect actual frame totals')
PY
