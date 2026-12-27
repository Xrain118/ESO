#!/usr/bin/env bash
set -eo pipefail
case "$1" in
  sitl) version=116; shadow=OFF ;;
  c2j) version=118; shadow=OFF ;;
  shadow) version=118; shadow=ON ;;
  *) exit 2 ;;
esac
exec bash "$(dirname "$0")/d0_isolate.sh" "$version" "$2" bash -ec '
  colcon build --base-paths "$REPO/src" --cmake-args -DCMAKE_BUILD_TYPE=Release -DPREGME_D0_SHADOW="$1"
  source install/local_setup.bash
  colcon test --base-paths "$REPO/src" --return-code-on-test-failure || failed=1
  colcon test-result --verbose
  exit "${failed:-0}"
' build "$shadow"
