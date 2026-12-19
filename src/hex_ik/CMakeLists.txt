cmake_minimum_required(VERSION 3.8)
project(hex_ik)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

# Pure-python library (hex_ik/leg_geometry.py) installed straight via CMake --
# no setup.py/setup.cfg, per project convention.
ament_python_install_package(${PROJECT_NAME})

install(PROGRAMS
  scripts/hex_ik_node.py
  scripts/joint_commands_to_trajectory.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  launch
  config
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
