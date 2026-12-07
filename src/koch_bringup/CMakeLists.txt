cmake_minimum_required(VERSION 3.8)
project(koch_bringup)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME})

install(PROGRAMS scripts/compliant_hold
  DESTINATION lib/${PROJECT_NAME})

ament_package()
