cmake_minimum_required(VERSION 3.14)
    project(lpv_gain_scheduled_controller)

    set(CMAKE_CXX_STANDARD 17)
    set(CMAKE_CXX_STANDARD_REQUIRED ON)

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

    include_directories(include ${EIGEN3_INCLUDE_DIRS} ${orocos_kdl_INCLUDE_DIRS})

    add_executable(node src/node.cpp)
    ament_target_dependencies(node rclcpp sensor_msgs geometry_msgs std_msgs std_srvs trajectory_msgs kdl_parser urdf)
    target_link_libraries(node Eigen3::Eigen ${orocos_kdl_LIBRARIES})

    install(TARGETS node DESTINATION lib/${PROJECT_NAME})
    install(DIRECTORY include config launch DESTINATION share/${PROJECT_NAME})
    install(FILES package.xml README.md DESTINATION share/${PROJECT_NAME})

    ament_package()
