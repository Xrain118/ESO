#!/usr/bin/env bash
# Usage: run_d0.sh SHADOW_INSTALL NEW_DIRECTORY
set -eo pipefail
exec bash "$(dirname "$0")/d0_isolate.sh" 118 "$2" bash -ec '
  export ROS_DOMAIN_ID=93
  source "$1/local_setup.bash"
  (cd "$MSGS/px4_msgs/share/px4_msgs/msg" &&
    sha256sum -c "$1/pregme_control/share/pregme_control/px4_inputs.sha256")
  exec python3 -B "$REPO/tools/m9/d0_replay.py" "$1" "$2"
' replay "$(realpath -e "$1")" "$HOME/px4-hil-artifacts/m9-c2-j-20261224/history.json"
