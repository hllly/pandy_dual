cmake_minimum_required(VERSION 3.14)
project(invdyn_pd_ruckig)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(control_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(kdl_parser REQUIRED)
find_package(orocos_kdl REQUIRED)
find_package(urdf REQUIRED)
find_package(pluginlib REQUIRED)
find_package(controller_interface REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(generate_parameter_library QUIET) # 可选
find_package(ruckig REQUIRED)

include_directories(
  include
  ${orocos_kdl_INCLUDE_DIRS}
)

# 核心逻辑的共享库
add_library(invdyn_core SHARED
  src/invdyn_core.cpp
)
ament_target_dependencies(invdyn_core
  rclcpp sensor_msgs std_msgs trajectory_msgs control_msgs
  kdl_parser urdf ruckig
)
target_link_libraries(invdyn_core ${orocos_kdl_LIBRARIES})

# 独立节点
add_executable(invdyn_node src/controller_node.cpp)
ament_target_dependencies(invdyn_node
  rclcpp rclcpp_action sensor_msgs std_msgs trajectory_msgs control_msgs std_srvs
  kdl_parser urdf ruckig
)
target_link_libraries(invdyn_node invdyn_core ${orocos_kdl_LIBRARIES})

# 控制器插件
add_library(invdyn_controller_plugin SHARED
  src/controller_plugin.cpp
)
ament_target_dependencies(invdyn_controller_plugin
  rclcpp rclcpp_action sensor_msgs std_msgs trajectory_msgs control_msgs
  kdl_parser urdf ruckig controller_interface hardware_interface pluginlib
)
target_link_libraries(invdyn_controller_plugin invdyn_core ${orocos_kdl_LIBRARIES})
pluginlib_export_plugin_description_file(controller_interface resource/invdyn_pd_ruckig_plugin.xml)

install(TARGETS invdyn_core invdyn_node invdyn_controller_plugin
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include launch config resource
  DESTINATION share/${PROJECT_NAME}
)
install(FILES package.xml README.md
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
