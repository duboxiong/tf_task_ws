// 第 1 题 · 静态 TF 广播器的实现（声明在 include/tf_task/static_tf_broadcaster.hpp）

#include "tf_task/static_tf_broadcaster.hpp"

#include <string>

#include "tf2/LinearMath/Quaternion.h"  // 欧拉角 -> 四元数

namespace tf_task
{

StaticTfBroadcaster::StaticTfBroadcaster(const rclcpp::NodeOptions & options)
: rclcpp::Node("static_tf_broadcaster", options)
{
  // ---- 1. 读取安装尺寸：默认值就是作业给的那组 ------------------
  //  名字都是相对 base_link 的：x 朝前、y 朝左、z 朝上（REP-103）
  const double x = this->declare_parameter<double>("x", 0.35);    // 前 0.35 m
  const double y = this->declare_parameter<double>("y", 0.0);     // 左右居中
  const double z = this->declare_parameter<double>("z", 0.18);    // 高 0.18 m
  const double roll = this->declare_parameter<double>("roll", 0.0);

  // 向下倾斜 10° = 10 * pi / 180 = 0.174533 rad。
  // 绕 +y 轴转正角，laser 的 z 轴向前倾，扫描平面就向下压 10°。
  const double pitch = this->declare_parameter<double>("pitch", 0.174533);
  const double yaw = this->declare_parameter<double>("yaw", 0.0);

  // 边是“父 -> 子”，写反了整棵树就反过来长
  const std::string parent_frame =
    this->declare_parameter<std::string>("parent_frame", "base_link");
  const std::string child_frame = this->declare_parameter<std::string>("child_frame", "laser");

  // ---- 2. 组装那条变换（存成成员，测试或其他节点可以直接读）----
  transform_.header.stamp = this->now();
  transform_.header.frame_id = parent_frame;
  transform_.child_frame_id = child_frame;

  transform_.transform.translation.x = x;
  transform_.transform.translation.y = y;
  transform_.transform.translation.z = z;

  // 旋转必须是四元数：setRPY 的参数顺序是 (roll, pitch, yaw)，
  // 所以 10° 的俯仰写在第二个参数上，即作业里的 q.setRPY(0, 0.1745, 0)。
  tf2::Quaternion q;
  q.setRPY(roll, pitch, yaw);
  q.normalize();  // 浮点累加后保证是单位四元数

  transform_.transform.rotation.x = q.x();
  transform_.transform.rotation.y = q.y();
  transform_.transform.rotation.z = q.z();
  transform_.transform.rotation.w = q.w();

  // ---- 3. 广播对象：这一行就是 /tf_static 的 publisher ----
  broadcaster_ = std::make_shared<tf2_ros::StaticTransformBroadcaster>(this);

  // 静态边发一次就够
  publish_static_tf();
}

const geometry_msgs::msg::TransformStamped & StaticTfBroadcaster::transform() const noexcept
{
  return transform_;
}

void StaticTfBroadcaster::publish_static_tf()
{
  broadcaster_->sendTransform(transform_);

  RCLCPP_INFO(
    this->get_logger(),
    "静态 TF %s -> %s  平移=(%.2f, %.2f, %.2f)  旋转=(%.4f, %.4f, %.4f, %.4f)",
    transform_.header.frame_id.c_str(), transform_.child_frame_id.c_str(),
    transform_.transform.translation.x, transform_.transform.translation.y,
    transform_.transform.translation.z,
    transform_.transform.rotation.x, transform_.transform.rotation.y,
    transform_.transform.rotation.z, transform_.transform.rotation.w);
}

}  // namespace tf_task
