// =====================================================================
//  第 1 题 · 静态 TF 广播器（base_link -> laser）
//
//  雷达装在底盘中心正前方 0.35 m、高 0.18 m、向下倾斜 10°。
//  这条边是安装尺寸，装好就不变，所以走 /tf_static（transient_local），
//  只发一次，晚启动的订阅者也能补收到。
//
//  这个头文件只声明“类长什么样”，实现放在 src/static_tf_broadcaster.cpp，
//  main() 放在 src/static_tf_broadcaster_main.cpp。
//  这样别的包可以只依赖这个类，不用关心 main 怎么写。
// =====================================================================
#ifndef TF_TASK__STATIC_TF_BROADCASTER_HPP_
#define TF_TASK__STATIC_TF_BROADCASTER_HPP_

#include <memory>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/static_transform_broadcaster.h"

namespace tf_task
{

/// 把一条固定的坐标关系发布到 /tf_static。
///
/// 单独跑一个进程：
///     auto node = std::make_shared<tf_task::StaticTfBroadcaster>();
///     rclcpp::spin(node);
///
/// 放进组合容器（rclcpp_components）：
///     构造函数的签名就是 (const rclcpp::NodeOptions &)，容器可以直接 add_node。
///
/// 参数（都有默认值，就是作业给的安装尺寸，可用 --ros-args -p 覆盖）：
///     x / y / z      平移，单位米
///     roll / pitch / yaw  欧拉角，单位弧度
///     parent_frame / child_frame  帧名
class StaticTfBroadcaster : public rclcpp::Node
{
public:
  /// options 默认为空，直接 new 出来就能用；作为组件加载时由容器传入。
  explicit StaticTfBroadcaster(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

  /// 已经发出去的那条变换。测试或其他节点可以直接读，不必再订阅话题。
  const geometry_msgs::msg::TransformStamped & transform() const noexcept;

private:
  /// 读参数 -> 组装 TransformStamped -> 发一次
  void publish_static_tf();

  std::shared_ptr<tf2_ros::StaticTransformBroadcaster> broadcaster_;
  geometry_msgs::msg::TransformStamped transform_;
};

}  // namespace tf_task

#endif  // TF_TASK__STATIC_TF_BROADCASTER_HPP_
