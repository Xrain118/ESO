cmake_minimum_required(VERSION 3.8)
project(pregme_control)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(OpenSSL REQUIRED)
find_package(px4_msgs REQUIRED)
# 未带版本号的分配器状态也有布局差异。与机载分支使用同一组八路摘要。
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

add_library(pregme_shadow src/shadow_observer.cpp src/shadow_profile.cpp)
target_link_libraries(pregme_shadow yaml-cpp OpenSSL::Crypto)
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
  rclcpp ament_index_cpp px4_msgs eso_interfaces pregme_core)
target_link_libraries(pregme_control_node pregme_runtime_config pregme_shadow)

install(FILES ../../config/dragonfly_sitl_frd_v1.yaml ../../config/dragonfly_roll300_frd_v1.yaml
  ../../config/paper_default.yaml
  DESTINATION share/${PROJECT_NAME}/config)
install(DIRECTORY include/ DESTINATION include)
install(TARGETS pregme_runtime_config pregme_shadow pregme_control_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  ament_add_gtest(test_tri_shadow test/test_tri_shadow.cpp)
  target_link_libraries(test_tri_shadow pregme_shadow)
  ament_add_gtest(test_runtime_config test/test_runtime_config.cpp)
  target_link_libraries(test_runtime_config pregme_runtime_config)
  ament_add_gtest(test_shadow_observer test/test_shadow_observer.cpp)
  target_link_libraries(test_shadow_observer pregme_shadow)
  if(PREGME_V118_READONLY)
    add_test(NAME c1_dds_readonly
      COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_c1_dds.py
        $<TARGET_FILE:pregme_control_node>)
    set_tests_properties(c1_dds_readonly PROPERTIES TIMEOUT 45
      ENVIRONMENT "ROS_LOCALHOST_ONLY=1;ROS_DOMAIN_ID=149")
  else()
    add_launch_test(test/test_node_safety.py TARGET test_node_safety TIMEOUT 30)
    add_launch_test(test/test_shadow_dragonfly.py TARGET test_shadow_dragonfly TIMEOUT 40)
    add_launch_test(test/test_shadow_dragonfly.py TARGET test_shadow_roll300 TIMEOUT 40)
    set_tests_properties(test_shadow_roll300 PROPERTIES RUN_SERIAL TRUE
      ENVIRONMENT "ROS_LOCALHOST_ONLY=1;ROS_DOMAIN_ID=148;PREGME_TEST_SCENARIO=roll300")
    set_tests_properties(test_node_safety test_shadow_dragonfly PROPERTIES
      RUN_SERIAL TRUE ENVIRONMENT "ROS_LOCALHOST_ONLY=1;ROS_DOMAIN_ID=148")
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
