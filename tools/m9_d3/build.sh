#!/bin/bash
set -euo pipefail
D=$HOME/ESO-m9-d0/src
R=$(realpath -m "$1")
[[ "$R" == "$PWD"/output/m9-d3/* ]] && mkdir "$R" || exit 1
export TMPDIR=$R
files=(tools/m9_d3/{plant,observe}.cpp tools/calibration/bridge/sensitivity.cpp "$D"/pregme_core/src/{eso,known_input}.cpp "$D"/pregme_control/src/shadow_observer.cpp)
sha256sum "${files[@]}" >"$R/sources.sha256"
for src in "${files[@]}"; do
  g++ -std=c++17 -I/usr/include/eigen3 -I"$D/pregme_core/include" -I"$D/pregme_control/include" -O3 -Wall -fPIC -c "$src" -o "$R/$(basename "$src").o" &
done
for job in $(jobs -p); do wait "$job"; done
g++ -Wl,-z,defs -shared "$R"/*.o -o "$R/d3.so"
