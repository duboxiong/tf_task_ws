cmake_minimum_required(VERSION 3.5)
project(tf_task)

# ---- 编译选项 ----------------------------------------------------------
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)          # Foxy 的默认标准，Humble 用 17 也能过
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# ---- 找依赖 ------------------------------------------------------------
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tf2 REQUIRED)            # 四元数等纯数学部分
find_package(tf2_ros REQUIRED)        # 广播器 / Buffer / Listener（通信部分）
find_package(geometry_msgs REQUIRED)  # TransformStamped
find_package(turtlesim REQUIRED)      # 第 2 题：turtlesim::msg::Pose

# ======================================================================
#  一、库：三个类的实现（头文件在 include/tf_task/）
#
#  把“节点类”编成库，好处是别的包可以 find_package(tf_task) 之后
#  直接 #include "tf_task/tf_listener.hpp" 复用，不必复制源码。
# ======================================================================
add_library(${PROJECT_NAME}_nodes SHARED
  src/static_tf_broadcaster.cpp
  src/dynamic_tf_broadcaster.cpp
  src/tf_listener.cpp
)

target_include_directories(${PROJECT_NAME}_nodes PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(${PROJECT_NAME}_nodes
  rclcpp tf2 tf2_ros geometry_msgs turtlesim
)

# ======================================================================
#  二、三个可执行文件：各自只放 main()
# ======================================================================
add_executable(static_tf_broadcaster src/static_tf_broadcaster_main.cpp)
target_link_libraries(static_tf_broadcaster ${PROJECT_NAME}_nodes)
ament_target_dependencies(static_tf_broadcaster
  rclcpp tf2 tf2_ros geometry_msgs turtlesim)

add_executable(dynamic_tf_broadcaster src/dynamic_tf_broadcaster_main.cpp)
target_link_libraries(dynamic_tf_broadcaster ${PROJECT_NAME}_nodes)
ament_target_dependencies(dynamic_tf_broadcaster
  rclcpp tf2 tf2_ros geometry_msgs turtlesim)

add_executable(tf_listener src/tf_listener_main.cpp)
target_link_libraries(tf_listener ${PROJECT_NAME}_nodes)
ament_target_dependencies(tf_listener
  rclcpp tf2 tf2_ros geometry_msgs turtlesim)

# ======================================================================
#  三、安装
# ======================================================================
# 库：带 EXPORT，别的包 find_package(tf_task) 就能链接
install(TARGETS ${PROJECT_NAME}_nodes
  EXPORT tf_task_targets
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

# 可执行文件
install(TARGETS
    static_tf_broadcaster
    dynamic_tf_broadcaster
    tf_listener
  DESTINATION lib/${PROJECT_NAME}
)

# 头文件：install/include/tf_task/*.hpp，外部 #include "tf_task/xxx.hpp"
install(DIRECTORY include/
  DESTINATION include
)

# launch 文件
install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

ament_export_targets(tf_task_targets HAS_LIBRARY_TARGET)
ament_export_dependencies(rclcpp tf2 tf2_ros geometry_msgs turtlesim)

ament_package()
