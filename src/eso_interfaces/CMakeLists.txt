cmake_minimum_required(VERSION 3.8)
project(eso_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/PregmeStatus.msg"
  "msg/FullControlTrace.msg"
  "msg/FullControlTraceV2.msg"
  "msg/FullControlLimits.msg"
  "msg/FullControlPairing.msg"
  "msg/HoverHandover.msg"
  "msg/SafetyEvent.msg"
  "msg/PregmeCorrection.msg"
  "msg/PregmeAllocation.msg"
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
