#!/bin/bash
set -euo pipefail
cd /opt/eso-flight/current
systemctl --no-pager show \
    -p ActiveState,SubState,MainPID,Result,ExecMainStatus,NRestarts eso-flight-recorder.service
exec /bin/bash tools/flight_ops/run.sh status
