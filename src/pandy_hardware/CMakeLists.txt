cmake_minimum_required(VERSION 3.16)
project(pandy_hardware)
add_compile_options(-Wall -Wextra -Wpedantic)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(pandy_interfaces REQUIRED)
add_library(${PROJECT_NAME} SHARED
  src/pandy_system.cpp
  src/can_lowlevel.cpp
)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(${PROJECT_NAME}
  rclcpp hardware_interface pluginlib pandy_interfaces)
install(TARGETS ${PROJECT_NAME} DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)
install(FILES pandy_hardware_plugin.xml DESTINATION share/${PROJECT_NAME})
ament_package()
