#!/bin/bash
set -eo pipefail
src=$(realpath "$(dirname "$0")")
bash "$1/tools/m9/d0_isolate.sh" 118 "$2" bash -ec '
  cmake -S "$1" -B build
  cmake --build build -j3
' d1 "$src"
