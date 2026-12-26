cmake_minimum_required(VERSION 3.8)
project(bbot_grasp_plugin)

# 1. 设置 C++ 标准 (Humble 推荐 C++17)
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

# 2. 查找依赖
find_package(ament_cmake REQUIRED)
find_package(gazebo_dev REQUIRED)   # 核心：提供 Gazebo 库和头文件路径
# find_package(gazebo_ros REQUIRED) # 如果你的插件未来会用到 ROS 2 接口，可以取消注释

# 3. 创建插件的共享库 (SHARED library)
add_library(bbot_grasp_plugin SHARED
  src/grasp_plugin.cpp
)

# 这行确保编译器能找到 gazebo/gazebo.hh
target_include_directories(bbot_grasp_plugin PRIVATE
  include
  ${GAZEBO_INCLUDE_DIRS}        # 添加 Gazebo 头文件路径
)

# 4. 指定头文件目录 (根据你的项目结构)
target_include_directories(bbot_grasp_plugin PRIVATE
  include
)

# 5. 链接 Gazebo 库
# 这是最关键的一步，${GAZEBO_LIBRARIES} 包含了 plugin 所需的物理、事件等所有底层库
target_link_libraries(bbot_grasp_plugin
  ${GAZEBO_LIBRARIES}
)

# 6. 安装插件库
# 必须安装到 lib 目录下（而不是 lib/${PROJECT_NAME}），Gazebo 才能通过插件名直接加载
install(TARGETS bbot_grasp_plugin
  LIBRARY DESTINATION lib
)

ament_package()