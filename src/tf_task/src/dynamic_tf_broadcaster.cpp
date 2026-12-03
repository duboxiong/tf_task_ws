// 第 2 题 · 动态 TF 广播器的实现
// （声明在 include/tf_task/dynamic_tf_broadcaster.hpp）

#include "tf_task/dynamic_tf_broadcaster.hpp"

#include <functional>
#include <string>

#include "tf2/LinearMath/Quaternion.h"  // setRPY

namespace tf_task
{

DynamicTfBroadcaster::DynamicTfBroadcaster(const rclcpp::NodeOptions & options)
: rclcpp::Node("dynamic_tf_broadcaster", options)
{
  parent_frame_ = this->declare_parameter<std::string>("parent_frame", "world");
  child_frame_ = this->declare_parameter<std::string>("child_frame", "turtle1");
  const std::string pose_topic =
    this->declare_parameter<std::string>("pose_topic", "/turtle1/pose");

  // 普通广播器：发到 /tf，QoS 是 volatile + keep_last，过期就被丢掉
  broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(this);

  // 订阅位姿，收到一帧就转发成一条 TF
  pose_sub_ = this->create_subscription<turtlesim::msg::Pose>(
    pose_topic, 10, std::bind(&DynamicTfBroadcaster::on_pose, this, std::placeholders::_1));

  last_transform_.header.frame_id = parent_frame_;
  last_transform_.child_frame_id = child_frame_;
  last_transform_.transform.rotation.w = 1.0;

  RCLCPP_INFO(
    this->get_logger(), "已订阅 %s，把位姿转发成动态 TF：%s -> %s",
    pose_topic.c_str(), parent_frame_.c_str(), child_frame_.c_str());
}

void DynamicTfBroadcaster::on_pose(const turtlesim::msg::Pose::SharedPtr msg)
{
  publish_pose(msg->x, msg->y, msg->theta);

  // /turtle1/pose 的频率是几十赫兹，每条都打印会把终端刷爆，
  // 所以用 THROTTLE 限制成 1 s 打印一次，方便演示时看数值在变。
  RCLCPP_INFO_THROTTLE(
    this->get_logger(), *this->get_clock(), 1000,
    "动态 TF %s -> %s : x=%.2f y=%.2f theta=%.2f rad",
    parent_frame_.c_str(), child_frame_.c_str(), msg->x, msg->y, msg->theta);
}

void DynamicTfBroadcaster::publish_pose(double x, double y, double theta)
{
  // 关键：每一帧都要刷新时间戳，这一帧描述的才是“此刻”的位姿
  last_transform_.header.stamp = this->now();

  // 平面运动：z 恒为 0
  last_transform_.transform.translation.x = x;
  last_transform_.transform.translation.y = y;
  last_transform_.transform.translation.z = 0.0;

  // 平面姿态只有一个朝向角 theta（弧度），所以只有 yaw 分量；
  // setRPY 的顺序是 (roll, pitch, yaw)，theta 放第三个。
  tf2::Quaternion q;
  q.setRPY(0.0, 0.0, theta);
  last_transform_.transform.rotation.x = q.x();
  last_transform_.transform.rotation.y = q.y();
  last_transform_.transform.rotation.z = q.z();
  last_transform_.transform.rotation.w = q.w();

  broadcaster_->sendTransform(last_transform_);
}

const geometry_msgs::msg::TransformStamped &
DynamicTfBroadcaster::last_transform() const noexcept
{
  return last_transform_;
}

}  // namespace tf_task
