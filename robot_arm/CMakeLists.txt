cmake_minimum_required(VERSION 3.8)
project(robot_arm)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# ================= 1. 依赖 =================
find_package(ament_cmake REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)

# ================= 2. 编译为共享库(插件) =================
add_library(${PROJECT_NAME} SHARED
  src/ARM_hardware.cpp
  src/ARM_interface.cpp
)

target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)

target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)

ament_target_dependencies(${PROJECT_NAME}
  hardware_interface
  pluginlib
  rclcpp
)

# ================= 3. 导出插件(关键!) =================
# 没有这句, ros2_control 找不到你的插件
pluginlib_export_plugin_description_file(hardware_interface arm_hardware.xml)

# ================= 4. 安装 =================
install(TARGETS ${PROJECT_NAME}
  DESTINATION lib
)
install(FILES arm_hardware.xml
  DESTINATION share/${PROJECT_NAME}
)

ament_export_libraries(${PROJECT_NAME})
ament_export_dependencies(hardware_interface pluginlib rclcpp)
ament_package()


