#!/usr/bin/env bash
# Run inside a new evidence/build directory with the matching install prefixes.
set -eo pipefail
umask 077
src=$(cd "$(dirname "$0")" && pwd)
p=$(realpath -e "$1/px4_msgs")
e=$(realpath -e "$2/eso_interfaces")
test ! -e c2k_record
includes=()
for dir in /opt/ros/humble/include/*/; do includes+=("-isystem" "$dir"); done
g++ -std=c++17 -O1 -Wall -Wextra -Wpedantic "${includes[@]}" \
  -I"$p/include/px4_msgs" -I"$e/include/eso_interfaces" "$src/c2k_record.cpp" \
  -Wl,-rpath-link,/opt/ros/humble/lib -L"$p/lib" -L"$e/lib" -L/opt/ros/humble/lib -lpx4_msgs__rosidl_typesupport_cpp \
  -leso_interfaces__rosidl_typesupport_cpp -lrclcpp -lstatistics_msgs__rosidl_typesupport_cpp \
  -lbuiltin_interfaces__rosidl_typesupport_cpp -lrosgraph_msgs__rosidl_typesupport_cpp \
  -llibstatistics_collector -lrcl -lrcl_interfaces__rosidl_typesupport_cpp -lrmw_implementation \
  -lrcpputils -lrosidl_runtime_c -lrcutils -lrmw -ltracetools -lrosidl_typesupport_cpp \
  -pthread -o c2k_record
sha256sum c2k_record "$src"/{c2k_record.cpp,build_c2k_record.sh}
