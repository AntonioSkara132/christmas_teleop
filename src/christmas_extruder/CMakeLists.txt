cmake_minimum_required(VERSION 3.8)
project(christmas_extruder)

find_package(ament_cmake REQUIRED)

install(PROGRAMS
  scripts/extruder_node.py
  scripts/extruder_button.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch config urdf meshes
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
