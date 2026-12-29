cmake_minimum_required(VERSION 3.8)
project(bbot_robot_arm)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# ========== 1. 依赖 ==========
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(robot_msgs REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(tf2 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)

# ========== 2. 编译节点 ==========
add_executable(moveit_pose src/moveit_pose.cpp)

target_include_directories(moveit_pose PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)

ament_target_dependencies(moveit_pose
  rclcpp
  robot_msgs
  moveit_ros_planning_interface
  tf2
  geometry_msgs
  std_msgs
)

# ========== 3. 安装节点 ==========
install(TARGETS moveit_pose
  DESTINATION lib/${PROJECT_NAME}
)

# ========== 4. 原有的资源安装（保留） ==========
install(
  DIRECTORY description
  DESTINATION share/${PROJECT_NAME}
)

# ⚠️ 以下 cube_localizer 相关代码是残留，已删除
# ament_target_dependencies(cube_localizer
#   robot_msgs
#   rclcpp_action
# )

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()