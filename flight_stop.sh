#!/bin/bash
set -euo pipefail
# Serialize upgrades and manual start/stop across independent logins.
exec 9</opt/eso-flight/.install.lock
flock --nonblock 9 || { echo "其他录包运维操作正在执行" >&2; exit 1; }
cd /opt/eso-flight/current
unit=eso-flight-recorder.service
if [[ "$(systemctl show -p ActiveState --value "$unit")" != active ]]; then
    echo "录包服务未处于 active，未执行停止。请核查 status 和 check。" >&2
    exit 1
fi
echo "等待后台排空队列、关包和落盘，请保持供电。"
sudo systemctl stop "$unit"
if [[ "$(systemctl show -p ActiveState --value "$unit")" != inactive ||
      "$(systemctl show -p Result --value "$unit")" != success ]]; then
    echo "停服异常，请保留现场并核查 journal。" >&2
    exit 1
fi
echo "服务已正常退出，正在独立检查存档。"
exec ./flight_check.sh
