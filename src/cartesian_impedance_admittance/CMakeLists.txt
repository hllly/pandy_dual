cmake_minimum_required(VERSION 3.14)
project(cartesian_impedance_admittance)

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
find_package(kdl_parser REQUIRED)
find_package(orocos_kdl REQUIRED)
find_package(urdf REQUIRED)
find_package(pluginlib REQUIRED)
find_package(controller_interface REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(Eigen3 REQUIRED)

include_directories(
  include
  ${orocos_kdl_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
)

# 核心库
add_library(cart_imp_core SHARED
  src/core.cpp
)
ament_target_dependencies(cart_imp_core
  rclcpp sensor_msgs geometry_msgs std_msgs std_srvs trajectory_msgs control_msgs
  kdl_parser urdf
)
target_link_libraries(cart_imp_core ${orocos_kdl_LIBRARIES} Eigen3::Eigen)

# 独立节点
add_executable(cart_imp_node src/node.cpp)
ament_target_dependencies(cart_imp_node
  rclcpp rclcpp_action sensor_msgs geometry_msgs std_msgs std_srvs trajectory_msgs control_msgs
  kdl_parser urdf
)
target_link_libraries(cart_imp_node cart_imp_core ${orocos_kdl_LIBRARIES} Eigen3::Eigen)

# ros2_control 插件
add_library(cart_imp_controller SHARED
  src/plugin.cpp
)
ament_target_dependencies(cart_imp_controller
  rclcpp rclcpp_action sensor_msgs geometry_msgs std_msgs std_srvs trajectory_msgs control_msgs
  kdl_parser urdf controller_interface hardware_interface pluginlib
)
target_link_libraries(cart_imp_controller cart_imp_core ${orocos_kdl_LIBRARIES} Eigen3::Eigen)
pluginlib_export_plugin_description_file(controller_interface resource/cartesian_impedance_admittance_plugin.xml)

install(TARGETS cart_imp_core cart_imp_node cart_imp_controller
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY include launch config resource
  DESTINATION share/${PROJECT_NAME})

install(FILES package.xml README.md
  DESTINATION share/${PROJECT_NAME})

ament_package()
