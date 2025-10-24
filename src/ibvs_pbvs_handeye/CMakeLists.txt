cmake_minimum_required(VERSION 3.14)
project(ibvs_pbvs_handeye)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components QUIET)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(image_transport REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(kdl_parser REQUIRED)
find_package(orocos_kdl REQUIRED)
find_package(urdf REQUIRED)

include_directories(
  include
  ${EIGEN3_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
  ${orocos_kdl_INCLUDE_DIRS}
)

# 核心库
add_library(vs_core SHARED
  src/vs_core.cpp
)
ament_target_dependencies(vs_core
  rclcpp sensor_msgs geometry_msgs std_msgs tf2 tf2_ros tf2_geometry_msgs
  kdl_parser urdf
)
target_link_libraries(vs_core Eigen3::Eigen ${orocos_kdl_LIBRARIES})

# 视觉伺服节点
add_executable(vs_node src/vs_node.cpp)
ament_target_dependencies(vs_node
  rclcpp sensor_msgs geometry_msgs std_msgs std_srvs tf2 tf2_ros tf2_geometry_msgs
  image_transport cv_bridge
)
target_link_libraries(vs_node vs_core ${OpenCV_LIBS} Eigen3::Eigen)

# 手眼标定节点
add_executable(handeye_node src/handeye_node.cpp)
ament_target_dependencies(handeye_node
  rclcpp sensor_msgs geometry_msgs std_msgs std_srvs tf2 tf2_ros tf2_geometry_msgs
  image_transport cv_bridge
)
target_link_libraries(handeye_node vs_core ${OpenCV_LIBS} Eigen3::Eigen)

install(TARGETS vs_node handeye_node vs_core
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY include launch config
  DESTINATION share/${PROJECT_NAME})

install(FILES package.xml README.md
  DESTINATION share/${PROJECT_NAME})

ament_package()
