cmake_minimum_required(VERSION 3.8)
project(team13_simulation)
find_package(ament_cmake REQUIRED)
install(DIRECTORY launch rviz worlds config maps DESTINATION share/${PROJECT_NAME})
install(PROGRAMS
  scripts/validate_navigation.py
  scripts/frontier_explorer.py
  scripts/save_exploration_map.py
  scripts/evaluate_coverage.py
  scripts/check_localization.py
  DESTINATION lib/${PROJECT_NAME})
# Sibling module imported by the installed exploration executable.
install(FILES scripts/frontier_geometry.py DESTINATION lib/${PROJECT_NAME})
if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(exploration tests TIMEOUT 60)
endif()
ament_package()
