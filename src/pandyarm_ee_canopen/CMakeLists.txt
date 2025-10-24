cmake_minimum_required(VERSION 3.16)
project(pandyarm_ee_canopen)
find_package(ament_cmake REQUIRED)
install(PROGRAMS
  scripts/gripper_canopen_node.py
  scripts/canopen_sdo.py
  scripts/cia402_common.py
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config urdf DESTINATION share/${PROJECT_NAME})
ament_package()
