cmake_minimum_required(VERSION 3.8)
project(pregme_control)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(px4_msgs REQUIRED)

# Unversioned topics can change layout too (e.g. ControlAllocatorStatus).
# Select the profile from all eight installed schemas, never from the branch name.
set(input_hashes "")
set(schema_manifest "")
foreach(msg VehicleLocalPosition VehicleAttitude VehicleAngularVelocity VehicleStatus
    ControlAllocatorStatus VehicleLocalPositionSetpoint VehicleThrustSetpoint VehicleTorqueSetpoint)
  set(schema "${px4_msgs_DIR}/../msg/${msg}.msg")
  set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${schema}")
  file(SHA256 "${schema}" msg_hash)
  string(APPEND input_hashes "${msg_hash}")
  string(APPEND schema_manifest "${msg_hash}  ${msg}.msg\n")
endforeach()
string(SHA256 profile_hash "${input_hashes}")
if(profile_hash STREQUAL "20c534fff30fa68c09aa5c70aa6d48144dc041cdbaa4403028de3cd911099fa8")
  set(PREGME_V118_READONLY ON)
  # Additional read-only clock evidence, separate from the eight data channels.
  set(sync_schema "${px4_msgs_DIR}/../msg/TimesyncStatus.msg")
  set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${sync_schema}")
  file(SHA256 "${sync_schema}" sync_hash)
  if(NOT sync_hash STREQUAL "244e915343f678a7a9895002d2f36983bfd4494a2a9167db70b01e2dc5a5566c")
    message(FATAL_ERROR "Unsupported PX4 v1.18 TimesyncStatus schema: ${sync_hash}")
  endif()
  string(APPEND schema_manifest "${sync_hash}  TimesyncStatus.msg\n")
elseif(profile_hash STREQUAL "c24eb99a6bfcb0cf7319222482092c33a0e862fd1764bd0fd49142fc1c18dba0")
  set(PREGME_V118_READONLY OFF)
else()
  message(FATAL_ERROR "Unsupported px4_msgs input schemas: ${profile_hash} in ${px4_msgs_DIR}")
endif()
message(STATUS "PX4 v1.18 C1 read-only: ${PREGME_V118_READONLY} (${px4_msgs_DIR})")
file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/px4_inputs.sha256" "${schema_manifest}")
install(FILES "${CMAKE_CURRENT_BINARY_DIR}/px4_inputs.sha256" DESTINATION share/${PROJECT_NAME})
find_package(eso_interfaces REQUIRED)
find_package(pregme_core REQUIRED)

add_library(pregme_runtime_config src/runtime_config.cpp)
target_include_directories(pregme_runtime_config PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_options(pregme_runtime_config PRIVATE -Wall -Wextra -Wpedantic)

add_library(pregme_shadow src/shadow_observer.cpp)
target_include_directories(pregme_shadow PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_options(pregme_shadow PRIVATE -Wall -Wextra -Wpedantic)
ament_target_dependencies(pregme_shadow pregme_core)

add_executable(pregme_control_node src/pregme_control_node.cpp)
if(PREGME_V118_READONLY)
  target_compile_definitions(pregme_control_node PRIVATE PREGME_V118_READONLY)
endif()
target_compile_options(pregme_control_node PRIVATE -Wall -Wextra -Wpedantic)
ament_target_dependencies(pregme_control_node
  rclcpp px4_msgs eso_interfaces pregme_core)
target_link_libraries(pregme_control_node pregme_runtime_config pregme_shadow)

install(DIRECTORY include/ DESTINATION include)
option(PREGME_D0_SHADOW "Isolated v1.18 observation build" OFF)
option(PREGME_D41_TRACE "Build isolated, synthetic-only D4.1 trace tests" OFF)
if(PREGME_D41_TRACE AND NOT (BUILD_TESTING AND PREGME_D0_SHADOW AND PREGME_V118_READONLY))
  message(FATAL_ERROR "D4.1 requires BUILD_TESTING, D0 shadow and v1.18")
endif()
set(node_target pregme_control_node)
if(PREGME_D0_SHADOW)
  if(NOT PREGME_V118_READONLY)
    message(FATAL_ERROR "D0 requires the v1.18 nine-schema profile")
  endif()
  find_package(OpenSSL REQUIRED)
  find_package(nlohmann_json REQUIRED)
  find_package(Eigen3 REQUIRED)
  set(node_target pregme_hardware_shadow)
  add_library(d0_node STATIC src/hardware_shadow.cpp src/hardware_profile.cpp)
  target_include_directories(d0_node PUBLIC include)
  target_compile_options(d0_node PRIVATE -Wall -Wextra -Wpedantic)
  ament_target_dependencies(d0_node rclcpp px4_msgs eso_interfaces pregme_core)
  target_link_libraries(d0_node pregme_shadow OpenSSL::Crypto nlohmann_json::nlohmann_json Eigen3::Eigen)
  add_executable(pregme_hardware_shadow src/hardware_main.cpp)
  target_link_libraries(pregme_hardware_shadow d0_node)
  if(BUILD_TESTING)
    add_executable(d0_synthetic_only src/hardware_main.cpp)
    target_compile_definitions(d0_synthetic_only PRIVATE D0_SYNTHETIC_ONLY)
    target_link_libraries(d0_synthetic_only d0_node)
  endif()
endif()
file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/px4_target" "${node_target}\n")
install(FILES "${CMAKE_CURRENT_BINARY_DIR}/px4_target" DESTINATION share/${PROJECT_NAME})
install(TARGETS pregme_runtime_config pregme_shadow ${node_target}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  if(PREGME_D0_SHADOW)
    if(PREGME_D41_TRACE)
      set(generator "${CMAKE_CURRENT_SOURCE_DIR}/../../tools/m9_d41/schema.py")
      set(status_msg "${CMAKE_CURRENT_SOURCE_DIR}/../eso_interfaces/msg/PregmeStatus.msg")
      set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${generator}" "${status_msg}")
      execute_process(COMMAND "${Python3_EXECUTABLE}" "${generator}" "${px4_msgs_DIR}/../msg"
        "${status_msg}" "${CMAKE_CURRENT_BINARY_DIR}" RESULT_VARIABLE generated)
      if(NOT generated EQUAL 0)
        message(FATAL_ERROR "D4.1 layout generation failed")
      endif()
      add_executable(d41_synthetic_only src/hardware_main.cpp src/hardware_shadow.cpp test/d41/trace.cpp)
      target_compile_definitions(d41_synthetic_only PRIVATE PREGME_D41_TRACE D0_SYNTHETIC_ONLY)
      target_include_directories(d41_synthetic_only PRIVATE test/d41 "${CMAKE_CURRENT_BINARY_DIR}")
      target_compile_options(d41_synthetic_only PRIVATE -Wall -Wextra -Wpedantic)
      target_link_libraries(d41_synthetic_only d0_node)
      ament_add_gtest(test_d41 test/d41/test_trace.cpp)
      target_include_directories(test_d41 PRIVATE test/d41)
      target_compile_definitions(test_d41 PRIVATE PREGME_D41_TRACE)
      target_link_libraries(test_d41 pregme_shadow)
      add_executable(d41_pressure test/d41/pressure.cpp test/d41/trace.cpp)
      target_link_libraries(d41_pressure OpenSSL::Crypto pthread)
      add_library(d41_lifecycle SHARED test/d41/lifecycle.cpp)
      ament_target_dependencies(d41_lifecycle rclcpp eso_interfaces)
      target_link_libraries(d41_lifecycle ${CMAKE_DL_LIBS})
    endif()
    add_library(d0_audit SHARED test/d0_audit.cpp)
    ament_target_dependencies(d0_audit rclcpp eso_interfaces)
    target_link_libraries(d0_audit ${CMAKE_DL_LIBS})
    ament_add_gtest(test_hardware_observer test/test_hardware_observer.cpp)
    target_link_libraries(test_hardware_observer pregme_shadow)
  endif()
  ament_add_gtest(test_runtime_config test/test_runtime_config.cpp)
  target_link_libraries(test_runtime_config pregme_runtime_config)
  ament_add_gtest(test_shadow_observer test/test_shadow_observer.cpp)
  target_link_libraries(test_shadow_observer pregme_shadow)
  if(PREGME_V118_READONLY)
    ament_add_gtest(test_source_time_guard test/test_source_time_guard.cpp)
    target_include_directories(test_source_time_guard PRIVATE include)
    add_test(NAME c1_dds_readonly
      COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_c1_dds.py
        $<TARGET_FILE:pregme_control_node>)
    set_tests_properties(c1_dds_readonly PROPERTIES TIMEOUT 45 ENVIRONMENT "ROS_LOCALHOST_ONLY=1")
  else()
    add_launch_test(test/test_node_safety.py TIMEOUT 45)
    add_test(NAME full_control_startup
      COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/check_full_startup.py
        $<TARGET_FILE:pregme_control_node> ${CMAKE_CURRENT_SOURCE_DIR}/../../config/sitl_x500.yaml)
    set_tests_properties(full_control_startup PROPERTIES TIMEOUT 10)
    add_test(NAME mode3_diagnostics
      COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_mode3_diagnostics.py
        $<TARGET_FILE:pregme_control_node> ${CMAKE_CURRENT_SOURCE_DIR}/../../config/sitl_x500.yaml)
    set_tests_properties(mode3_diagnostics PROPERTIES TIMEOUT 25)
  endif()
  add_test(
    NAME source_contract
    COMMAND ${CMAKE_COMMAND}
      -DSOURCE_ROOT=${CMAKE_CURRENT_SOURCE_DIR}
      -P ${CMAKE_CURRENT_SOURCE_DIR}/test/source_contract.cmake)
  add_test(
    NAME config_contract
    COMMAND ${Python3_EXECUTABLE}
      ${CMAKE_CURRENT_SOURCE_DIR}/test/config_contract.py
      --repo-root ${CMAKE_CURRENT_SOURCE_DIR}/../..)
endif()

ament_package()
