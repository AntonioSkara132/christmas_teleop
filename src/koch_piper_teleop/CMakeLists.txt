cmake_minimum_required(VERSION 3.8)
project(koch_piper_teleop)

find_package(ament_cmake REQUIRED)

install(PROGRAMS
  scripts/koch_piper_teleop.py
  scripts/clutch_gui.py
  scripts/koch_piper_servo.py
  scripts/load_planning_space.py
  test/fake_piper.py
  test/closed_loop_test.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch config urdf test
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
