#!/bin/bash
set -euo pipefail
# Serialize upgrades and manual start/stop across independent logins.
exec 9</opt/eso-flight/.install.lock
flock --nonblock 9 || { echo "其他录包运维操作正在执行" >&2; exit 1; }
cd /opt/eso-flight/current
unit=eso-flight-recorder.service
# A second request can never spawn a second service instance.
state=$(systemctl show -p ActiveState --value "$unit")
if [[ "$state" != inactive && "$state" != failed ]]; then
    echo "未启动新会话，当前状态 $state。请查看 ./flight_status.sh" >&2
    exit 1
fi
/usr/bin/python3 -B tools/flight_ops/install.py --check-installed
sudo systemctl start "$unit"
systemctl is-active --quiet "$unit"
exec ./flight_status.sh
