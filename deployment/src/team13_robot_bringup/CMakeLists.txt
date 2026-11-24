cmake_minimum_required(VERSION 3.8)
project(team13_robot_bringup)
find_package(ament_cmake REQUIRED)
# Hardware-only package: no Gazebo, no simulator ground truth.
install(DIRECTORY launch config maps behavior_trees rviz DESTINATION share/${PROJECT_NAME})
install(PROGRAMS
  scripts/motion_gate.py
  scripts/preflight_check.py
  DESTINATION lib/${PROJECT_NAME})
if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(bringup test TIMEOUT 60)
endif()
ament_package()
