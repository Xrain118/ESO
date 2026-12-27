#!/bin/bash
set -eo pipefail
case "$3" in normal|faults|disabled) ;; *) exit 2;; esac
exec bash "$(dirname "$0")/../m9/d0_isolate.sh" 118 "$2" bash -ec '
  export ROS_DOMAIN_ID=93
  source "$1/install/local_setup.bash"
  b="$1/build/pregme_control"
  (cd "$MSGS/px4_msgs/share/px4_msgs/msg" && sha256sum -c "$b/px4_inputs.sha256")
  cp "$b/layout.json" .
  sha256sum "$b"/{d41_synthetic_only,d0_synthetic_only,libd41_lifecycle.so} > binaries.sha256
  ldd "$b/d41_synthetic_only" > dependencies.txt
  awk "/=> \//{print \$3}" dependencies.txt | xargs sha256sum > dependencies.sha256
  python3 -B "$REPO/tools/m9/d0_replay.py" "$1/install" "$2" "$3"
  if [[ $3 == disabled ]]; then test ! -e events.bin; else test -s events.bin; fi
' replay "$(realpath -e "$1")" "$HOME/px4-hil-artifacts/m9-c2-j-20261224/history.json" "$3"
