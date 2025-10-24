cmake_minimum_required(VERSION 3.14)
project(spirgrip_controller)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(Eigen3 REQUIRED)

include_directories(include ${EIGEN3_INCLUDE_DIRS})

add_library(spir_core SHARED
  src/core.hpp
  src/core.cpp
)
target_link_libraries(spir_core Eigen3::Eigen)
ament_target_dependencies(spir_core
  rclcpp sensor_msgs geometry_msgs std_msgs std_srvs trajectory_msgs nav_msgs visualization_msgs
)

add_executable(spir_node src/node.cpp)
target_link_libraries(spir_node spir_core Eigen3::Eigen)
ament_target_dependencies(spir_node
  rclcpp sensor_msgs geometry_msgs std_msgs std_srvs trajectory_msgs nav_msgs visualization_msgs
)

install(TARGETS spir_core spir_node
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY include config launch
  DESTINATION share/${PROJECT_NAME})

install(FILES package.xml README.md
  DESTINATION share/${PROJECT_NAME})

ament_package()
