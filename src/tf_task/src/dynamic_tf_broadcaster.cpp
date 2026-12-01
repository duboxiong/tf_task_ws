// =====================================================================
//  第 2 题 · 动态 TF 广播器
//
//  场景：先跑 turtlesim_node 和 turtle_teleop_key，小乌龟会在窗口里动。
//  任务：订阅 /turtle1/pose，把小乌龟的位姿实时发布成一条 world -> turtle1 的动态边。
//
//  为什么必须是动态的：
//    小乌龟每一帧都在动，位姿不是常量，所以不能只发一次（那是 /tf_static）；
//    而且每发一次都要换上新的时间戳，否则 tf2 的缓存里永远是同一个时刻，
//    查询"当前时刻"时会报外推失败。
//
//  编译：colcon build --packages-select tf_task
//  终端 1：ros2 run turtlesim turtlesim_node
//  终端 2：ros2 run turtlesim turtle_teleop_key
//  终端 3：ros2 run tf_task dynamic_tf_broadcaster
//  查看  ：ros2 run tf2_ros tf2_echo world turtle1
// =====================================================================

#include <functional>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "tf2/LinearMath/Quaternion.h"           // setRPY
#include "tf2_ros/transform_broadcaster.h"       // 普通（动态）广播器
#include "turtlesim/msg/pose.hpp"                // 小乌龟位姿消息

class DynamicTfBroadcaster : public rclcpp::Node
{
public:
  DynamicTfBroadcaster()
  : Node("dynamic_tf_broadcaster")
  {
    parent_frame_ = this->declare_parameter<std::string>("parent_frame", "world");
    child_frame_ = this->declare_parameter<std::string>("child_frame", "turtle1");

    // 普通广播器：发到 /tf，QoS 是 volatile + keep_last，过期就被丢掉。
    broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(this);

    // 订阅小乌龟位姿，有回调就"转发"成一条 TF
    pose_sub_ = this->create_subscription<turtlesim::msg::Pose>(
      "/turtle1/pose", 10,
      std::bind(&DynamicTfBroadcaster::on_pose, this, std::placeholders::_1));

    RCLCPP_INFO(
      this->get_logger(),
      "已订阅 /turtle1/pose，把位姿转发成动态 TF：%s -> %s",
      parent_frame_.c_str(), child_frame_.c_str());
  }

private:
  // 回调函数传入小乌龟位姿：turtlesim/msg/Pose 只有
  //   float32 x, y, theta, linear_velocity, angular_velocity
  // 没有 header，所以时间戳用节点当前时间。
  void on_pose(const turtlesim::msg::Pose::SharedPtr msg)
  {
    geometry_msgs::msg::TransformStamped t;

    // 关键：每一帧都要刷新时间戳，这一帧描述的才是"此刻"的位姿。
    t.header.stamp = this->now();
    t.header.frame_id = parent_frame_;   // 父：world（turtlesim 的世界系）
    t.child_frame_id = child_frame_;     // 子：turtle1

    // 平面运动：z 恒为 0，直接用 x / y
    t.transform.translation.x = msg->x;
    t.transform.translation.y = msg->y;
    t.transform.translation.z = 0.0;

    // 小乌龟只有朝向角 theta（弧度），所以只有 yaw 分量：
    //   roll = 0, pitch = 0, yaw = theta
    // 注意 setRPY 的参数顺序是 (roll, pitch, yaw)，theta 放第三个。
    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, msg->theta);
    t.transform.rotation.x = q.x();
    t.transform.rotation.y = q.y();
    t.transform.rotation.z = q.z();
    t.transform.rotation.w = q.w();

    broadcaster_->sendTransform(t);

    // /turtle1/pose 的频率是几十赫兹，每条都打印会把终端刷爆，
    // 所以用 THROTTLE 限制成 1 s 打印一次，方便演示时看数值在变。
    RCLCPP_INFO_THROTTLE(
      this->get_logger(), *this->get_clock(), 1000,
      "动态 TF %s -> %s : x=%.2f y=%.2f theta=%.2f rad",
      parent_frame_.c_str(), child_frame_.c_str(), msg->x, msg->y, msg->theta);
  }

  std::string parent_frame_;
  std::string child_frame_;

  std::shared_ptr<tf2_ros::TransformBroadcaster> broadcaster_;
  rclcpp::Subscription<turtlesim::msg::Pose>::SharedPtr pose_sub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<DynamicTfBroadcaster>());
  rclcpp::shutdown();
  return 0;
}
