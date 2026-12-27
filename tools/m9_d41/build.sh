#!/bin/bash
set -eo pipefail
exec bash "$(dirname "$0")/../m9/d0_isolate.sh" 118 "$1" bash -ec '
  colcon build --base-paths "$REPO/src" --cmake-args -DCMAKE_BUILD_TYPE=Release -DPREGME_D0_SHADOW=ON -DPREGME_D41_TRACE=ON
  source install/local_setup.bash
  test -z "$(find install -iname "*d41*" -print -quit)"
  colcon test --base-paths "$REPO/src" --return-code-on-test-failure
  colcon test-result --verbose'
