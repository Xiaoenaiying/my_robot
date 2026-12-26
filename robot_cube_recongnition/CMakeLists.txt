cmake_minimum_required(VERSION 3.8)
project(robot_cube_recongnition)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(OpenCV REQUIRED)
find_package(eigen3_cmake_module REQUIRED)
find_package(Eigen3 REQUIRED)
add_executable(cube_localizer
  src/cube_localizer.cpp
)

# ✅ 关键：把包自身的 include 目录加入搜索路径
target_include_directories(cube_localizer PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include>"
)

# 统一使用现代链接方式，一次性关联所有依赖
target_link_libraries(cube_localizer
  rclcpp::rclcpp
  cv_bridge::cv_bridge
  sensor_msgs::sensor_msgs
  tf2::tf2
  tf2_ros::tf2_ros
  Eigen3::Eigen
  ${OpenCV_LIBS}
)

# 安装可执行文件
install(TARGETS cube_localizer
  DESTINATION lib/${PROJECT_NAME}
)

# ✅ 安装头文件目录（供其他包或自身运行时使用）
install(DIRECTORY include/
  DESTINATION include/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()