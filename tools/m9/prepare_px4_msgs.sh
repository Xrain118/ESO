#!/usr/bin/env bash
# Match the interface export in PX4's sync_to_px4_msgs workflow, in a fresh workspace.
set -eo pipefail
px4=${1:?PX4 v1.18.0 source directory required}
template=${2:?px4_msgs packaging template required}
workspace=${3:?new workspace required}
test "$(git -C "$px4" rev-parse HEAD)" = 935addf1d6bec6e955b155494a52e7eb4b750eb3
git -C "$px4" diff --exit-code HEAD -- msg srv
test "$(git -C "$template" rev-parse HEAD)" = 392e831c1f659429ca83902e66820d7094591410
target="$workspace/src/px4_msgs"
mkdir -p "$workspace/src"
mkdir "$target"
git -C "$template" archive HEAD CMakeLists.txt package.xml LICENSE | tar -xf - -C "$target"
for kind in msg srv; do
  mkdir "$target/$kind"
  git -C "$px4" ls-tree -r --name-only HEAD -- "$kind" |
    grep -E "^$kind/(versioned/)?[^/]+[.]$kind$" |
    while read -r file; do
      test ! -e "$target/$kind/${file##*/}"
      cp "$px4/$file" "$target/$kind/"
    done
done
(cd "$target" && sha256sum msg/*.msg srv/*.srv > ../../interfaces.sha256)
