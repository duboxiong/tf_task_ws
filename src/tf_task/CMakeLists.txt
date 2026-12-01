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

# ---- 第 1 题：静态广播 base_link -> laser ------------------------------
add_executable(static_tf_broadcaster src/static_tf_broadcaster.cpp)
ament_target_dependencies(static_tf_broadcaster
  rclcpp tf2 tf2_ros geometry_msgs)

# ---- 第 2 题：动态广播 world -> turtle1 --------------------------------
add_executable(dynamic_tf_broadcaster src/dynamic_tf_broadcaster.cpp)
ament_target_dependencies(dynamic_tf_broadcaster
  rclcpp tf2 tf2_ros geometry_msgs turtlesim)

# ---- 第 3 题：监听器，查 base_link <- laser ---------------------------
add_executable(tf_listener src/tf_listener.cpp)
ament_target_dependencies(tf_listener
  rclcpp tf2 tf2_ros geometry_msgs)

# ---- 安装 --------------------------------------------------------------
install(TARGETS
    static_tf_broadcaster
    dynamic_tf_broadcaster
    tf_listener
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME})

ament_package()
