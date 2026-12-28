#!/usr/bin/env bash
# Host-only, no driver, serial port, network or ROS.
set -eo pipefail
umask 077
test "$#" = 3
here=$(cd "$(dirname "$0")" && pwd)
src=$(realpath -e "$1")
csv=$(realpath -e "$2/exchanges.csv")
out=$(realpath -m "$3")
mkdir "$out"
cd "$out"
exec env -i PATH=/usr/sbin:/usr/bin:/sbin:/bin LANG=C.UTF-8 HOME="$out" \
  PARENT_NET="$(readlink /proc/self/ns/net)" PARENT_IPC="$(readlink /proc/self/ns/ipc)" \
  PARENT_SHM="$(stat -c %d /dev/shm)" unshare -Urnmi bash --noprofile --norc -ec '
    mount --make-rprivate /
    mount -t tmpfs -o nodev,nosuid,size=64M tmpfs /dev/shm
    ip link set lo up
    exec bash "$1/transport_build.sh" "$1" "$2" "$3"
  ' isolated "$here" "$src" "$csv"
