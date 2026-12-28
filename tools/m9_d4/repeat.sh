#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/../.."
unset ROS_DOMAIN_ID
export OPENBLAS_NUM_THREADS=1 PYTHONPATH="$PWD/output/m9-d1/deps" PYTHONDONTWRITEBYTECODE=1
sha256sum -c output/m9-d4/baseline/contract.sha256
R=$(mktemp -d output/m9-d4/repeat.XXXXXXXX)
echo "$R"
run_history() {
  local name="$1" rc=0
  shift
  python3 -B -m tools.m9_d4 run --out "$R/$name" --input "$@" || rc=$?
  if [[ $rc != 3 && $rc != 4 && $rc != 0 ]]; then return "$rc"; fi
}
python3 -B -m tools.m9_d4 test --out "$R/tests"
run_history M0 "$HOME/px4-hil-artifacts/ESO-M9-C2-K-M0-SEAL-20261227-1206.zip"
for n in {1..6}; do run_history "trial$n" "$HOME/m9-d0-runs/final/trial$n"; done
run_history T10 output/m9-d1.1/delivery/trace --phases output/m9-d1/history/phases.csv
run_history G5 output/m9-d1/history/flights/1301/0/px4/log/2026-11-28/04_18_28.ulg
run_history D2 output/m9-d2/delivery/study
run_history D3 output/m9-d3/series01
run_history voltage output/m9-d3/series01/standard/deterministic/voltage.npz
run_history burst output/m9-d3/series01/standard/timing/burst.npz
run_history input100 output/m9-d3/series01/standard/timing/input100.npz
python3 -B -m tools.m9_d4.verify "$R"
