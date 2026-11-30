cmake_minimum_required(VERSION 3.8)
project(eso_bringup)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
install(FILES ../../config/onboard_default.yaml DESTINATION share/${PROJECT_NAME}/config)
install(DIRECTORY deploy DESTINATION share/${PROJECT_NAME})

ament_package()
