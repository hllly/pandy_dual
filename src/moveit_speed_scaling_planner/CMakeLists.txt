cmake_minimum_required(VERSION 3.14)
project(moveit_speed_scaling_planner)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(control_msgs REQUIRED)
find_package(moveit_core REQUIRED)
find_package(moveit_ros_planning REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(planning_scene_monitor REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

include_directories(include)

add_executable(planner_node src/planner_node.cpp)
ament_target_dependencies(planner_node
  rclcpp rclcpp_action sensor_msgs geometry_msgs std_msgs std_srvs
  trajectory_msgs control_msgs moveit_core moveit_ros_planning
  moveit_ros_planning_interface moveit_msgs planning_scene_monitor
  tf2 tf2_geometry_msgs
)

install(TARGETS planner_node
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY include launch config
  DESTINATION share/${PROJECT_NAME})

install(FILES package.xml README.md
  DESTINATION share/${PROJECT_NAME})

ament_package()
