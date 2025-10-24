cmake_minimum_required(VERSION 3.8)
project(pandy_dual_arm_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)

set(MSG_FILES
)

set(ACTION_FILES
  action/DualArmMove.action
)

rosidl_generate_interfaces(${PROJECT_NAME}
  ${MSG_FILES}
  ${ACTION_FILES}
  DEPENDENCIES trajectory_msgs builtin_interfaces
)

ament_export_dependencies(rosidl_default_runtime trajectory_msgs builtin_interfaces)
ament_package()
