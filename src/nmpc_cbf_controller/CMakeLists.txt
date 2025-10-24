cmake_minimum_required(VERSION 3.14)
project(nmpc_cbf_controller)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

option(USE_ACADOS "Build with acados NMPC backend" OFF)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(kdl_parser REQUIRED)
find_package(orocos_kdl REQUIRED)
find_package(urdf REQUIRED)
find_package(Eigen3 REQUIRED)

include_directories(
  include
  ${EIGEN3_INCLUDE_DIRS}
  ${orocos_kdl_INCLUDE_DIRS}
)

if(USE_ACADOS)
  # 使用者需要设置 ACADOS_INSTALL_DIR 或自行提供头文件与库路径
  if(NOT DEFINED ENV{ACADOS_INSTALL_DIR})
    message(FATAL_ERROR "USE_ACADOS=ON but ACADOS_INSTALL_DIR is not set")
  endif()
  set(ACADOS_DIR $ENV{ACADOS_INSTALL_DIR})
  include_directories(${ACADOS_DIR}/include ${ACADOS_DIR}/include/blasfeo/include ${ACADOS_DIR}/include/hpipm/include)
  link_directories(${ACADOS_DIR}/lib)
  add_definitions(-DUSE_ACADOS)
endif()

add_library(nmpc_cbf_core SHARED
  src/core.cpp
)
ament_target_dependencies(nmpc_cbf_core
  rclcpp sensor_msgs geometry_msgs std_msgs std_srvs trajectory_msgs
  kdl_parser urdf
)
target_link_libraries(nmpc_cbf_core ${orocos_kdl_LIBRARIES} Eigen3::Eigen)

add_executable(nmpc_cbf_node src/node.cpp)
ament_target_dependencies(nmpc_cbf_node
  rclcpp sensor_msgs geometry_msgs std_msgs std_srvs trajectory_msgs
  kdl_parser urdf
)
target_link_libraries(nmpc_cbf_node nmpc_cbf_core ${orocos_kdl_LIBRARIES} Eigen3::Eigen)

install(TARGETS nmpc_cbf_core nmpc_cbf_node
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include launch config
  DESTINATION share/${PROJECT_NAME})
install(FILES package.xml README.md
  DESTINATION share/${PROJECT_NAME})

ament_package()
