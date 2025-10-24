cmake_minimum_required(VERSION 3.14)
project(se3_intelligent_impedance)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(pluginlib REQUIRED)
find_package(controller_interface REQUIRED)
find_package(hardware_interface REQUIRED)
# Eigen3：优先使用 eigen3_cmake_module，其次使用 config 模式
find_package(eigen3_cmake_module QUIET)
find_package(Eigen3 3.3 REQUIRED NO_MODULE)

include_directories(include ${EIGEN3_INCLUDE_DIRS})

add_library(se3_int_impedance_controller SHARED
  src/se3_int_impedance_controller.cpp
)
target_include_directories(se3_int_impedance_controller PUBLIC include)
ament_target_dependencies(se3_int_impedance_controller
  rclcpp pluginlib controller_interface hardware_interface
)
target_link_libraries(se3_int_impedance_controller Eigen3::Eigen)

pluginlib_export_plugin_description_file(controller_interface resource/se3_int_impedance_controller.xml)

install(DIRECTORY include/ DESTINATION include)
install(TARGETS se3_int_impedance_controller
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(FILES resource/se3_int_impedance_controller.xml
  DESTINATION share/${PROJECT_NAME}/resource)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

ament_package()
