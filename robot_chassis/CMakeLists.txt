cmake_minimum_required(VERSION 3.8)
project(robot_chassis)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(Threads REQUIRED)
find_package(pluginlib REQUIRED)

# ═══ ros2_control 硬件插件库 ═══
add_library(robot_chassis SHARED
    src/origintank_base_interface.cpp
    src/origintank_base.cpp
)
target_include_directories(robot_chassis PRIVATE
    include
)
ament_target_dependencies(robot_chassis
    hardware_interface
    pluginlib
    rclcpp
    rclcpp_lifecycle
    tf2
)
pluginlib_export_plugin_description_file(hardware_interface origintank_base_interface.xml)

install(TARGETS robot_chassis
    LIBRARY DESTINATION lib
    ARCHIVE DESTINATION lib
    RUNTIME DESTINATION bin
)

# ═══ 安装资源 ═══
install(PROGRAMS
    src/nav2_pose.py
    DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY launch/ DESTINATION share/${PROJECT_NAME}/launch)
install(DIRECTORY config/ DESTINATION share/${PROJECT_NAME}/config)
install(DIRECTORY description/ DESTINATION share/${PROJECT_NAME}/description)
install(DIRECTORY maps/ DESTINATION share/${PROJECT_NAME}/maps)
install(DIRECTORY include/ DESTINATION include)

ament_export_include_directories(include)
ament_export_dependencies(hardware_interface pluginlib rclcpp rclcpp_lifecycle)
ament_export_libraries(robot_chassis)

ament_package()
