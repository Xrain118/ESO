cmake_minimum_required(VERSION 3.8)
project(pregme_core)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

option(BUILD_TESTING "Build development tests (available in research branch)" OFF)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED NO_MODULE)

add_library(${PROJECT_NAME}
  src/full_control.cpp
  src/known_input.cpp
  src/eso.cpp
  src/safety_gate.cpp)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(${PROJECT_NAME} PRIVATE Eigen3::Eigen)
target_compile_options(${PROJECT_NAME} PRIVATE -Wall -Wextra -Wpedantic)

install(DIRECTORY include/ DESTINATION include)
install(TARGETS ${PROJECT_NAME} EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

ament_export_include_directories(include)
ament_export_dependencies(Eigen3)
ament_export_libraries(${PROJECT_NAME})
ament_export_targets(export_${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  function(add_pregme_gtest target source)
    ament_add_gtest(${target} ${source})
    target_link_libraries(${target} ${PROJECT_NAME})
    target_compile_options(${target} PRIVATE -Wall -Wextra -Wpedantic)
  endfunction()

  add_pregme_gtest(test_full_control test/test_full_control.cpp)
  target_link_libraries(test_full_control Eigen3::Eigen)
  target_compile_definitions(test_full_control PRIVATE
    PREGME_CONTROL_FIXTURES="${CMAKE_CURRENT_SOURCE_DIR}/../../test/pregme/data")
  add_pregme_gtest(test_hover_admission test/test_hover_admission.cpp)
  add_pregme_gtest(test_safety_gate test/test_safety_gate.cpp)
  add_pregme_gtest(test_variable_gain test/test_variable_gain.cpp)
  add_pregme_gtest(test_eso_golden test/test_eso_golden.cpp)
  target_include_directories(test_eso_golden PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/test/data)
  add_pregme_gtest(test_eso_boundaries test/test_eso_boundaries.cpp)
  add_pregme_gtest(test_envelope test/test_envelope.cpp)
endif()

ament_package()
