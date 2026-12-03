// =====================================================================
//  第 2 题 · 动态 TF 广播器（world -> turtle1）
//
//  订阅 /turtle1/pose，把小乌龟的平面位姿实时转成一条动态边发到 /tf。
//  动态边必须每帧刷新时间戳，否则 tf2 缓存里永远是同一个时刻，
//  查询“当前时刻”会直接报外推失败。
//
//  实现见 src/dynamic_tf_broadcaster.cpp，
//  main() 见 src/dynamic_tf_broadcaster_main.cpp。
// =====================================================================
#ifndef TF_TASK__DYNAMIC_TF_BROADCASTER_HPP_
#define TF_TASK__DYNAMIC_TF_BROADCASTER_HPP_

#include <memory>
#include <string>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/transform_broadcaster.h"
#include "turtlesim/msg/pose.hpp"

namespace tf_task
{

/// 把一路平面位姿转发成 /tf 上的动态边。
///
/// 参数：
///     parent_frame  父帧，默认 world
///     child_frame   子帧，默认 turtle1
///     pose_topic    订阅的话题，默认 /turtle1/pose
class DynamicTfBroadcaster : public rclcpp::Node
{
public:
  explicit DynamicTfBroadcaster(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

  /// 用平面位姿发布一条变换。
  ///
  /// 从 turtlesim 的消息转换是内部调用的，但这个方法本身不依赖 turtlesim：
  /// 换成里程计、仿真器或自己算出来的位姿，都可以直接调它。
  void publish_pose(double x, double y, double theta);

  /// 最近一次发出去的变换（方便测试/复用）。
  const geometry_msgs::msg::TransformStamped & last_transform() const noexcept;

private:
  /// 订阅回调：把 turtlesim 的 Pose 交给 publish_pose()
  void on_pose(const turtlesim::msg::Pose::SharedPtr msg);

  std::string parent_frame_;
  std::string child_frame_;

  std::shared_ptr<tf2_ros::TransformBroadcaster> broadcaster_;
  rclcpp::Subscription<turtlesim::msg::Pose>::SharedPtr pose_sub_;
  geometry_msgs::msg::TransformStamped last_transform_;
};

}  // namespace tf_task

#endif  // TF_TASK__DYNAMIC_TF_BROADCASTER_HPP_
