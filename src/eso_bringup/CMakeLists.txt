cmake_minimum_required(VERSION 3.8)
project(eso_bringup)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
option(PREGME_D0_SHADOW "Isolated v1.18 observation build" OFF)
if(PREGME_D0_SHADOW)
  install(FILES ../../config/px4_v118_shadow.yaml DESTINATION share/${PROJECT_NAME}/config)
else()
  install(DIRECTORY ../../config DESTINATION share/${PROJECT_NAME})
  install(DIRECTORY deploy DESTINATION share/${PROJECT_NAME})
endif()

ament_package()
