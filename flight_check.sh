#!/bin/bash
set -euo pipefail
# Resolve a relative session before changing into the installed release.
args=()
case $# in
  0) ;;
  1) session=$(realpath -e -- "$1"); args+=("$session") ;;
  *) echo "用法: $0 [会话目录]" >&2; exit 64 ;;
esac
cd /opt/eso-flight/current
exec /bin/bash tools/flight_ops/run.sh check "${args[@]}"
