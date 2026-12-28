#!/bin/bash
set -eu
p=$1
a="$p/src/lib/control_allocation/control_allocation"
test ! -e "$2"
g++ -std=c++17 -D__PX4_POSIX -D__EXPORT= -I"$p/build/cuav_fmu-v6x_default" -I"$p/src/lib" \
  -I"$p/src/lib/matrix" -I"$p/platforms/common/include" -I"$a" -I"$p/platforms/common" \
  "$(dirname "$0")/geninv.cpp" "$a"/ControlAllocation{,PseudoInverse}.cpp -o "$2"
