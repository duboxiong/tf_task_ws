// =====================================================================
//  第 1 题 · 静态 TF 广播器
//
//  场景：雷达装在底盘中心正前方 0.35 m、高 0.18 m 处，并且向下倾斜 10°。
//  任务：发一条 base_link -> laser 的边。
//
//  为什么用 StaticTransformBroadcaster：
//    这条边是安装尺寸，装完就不变了。它发到 /tf_static 话题（QoS 是
//    transient_local），只发一次，晚启动的订阅者也能补收到，不存在"过期"。
//
//  编译：colcon build --packages-select tf_task
//  运行：ros2 run tf_task static_tf_broadcaster
//  查看：ros2 run tf2_ros tf2_echo base_link laser
// =====================================================================

#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "tf2/LinearMath/Quaternion.h"          // 欧拉角 -> 四元数
#include "tf2_ros/static_transform_broadcaster.h"

class StaticTfBroadcaster : public rclcpp::Node
{
public:
  StaticTfBroadcaster()
  : Node("static_tf_broadcaster")
  {
    // ---- 1. 参数：默认值就是作业给的安装尺寸，可用 -p 覆盖 ----------
    //  名字都是相对 base_link 的：x 朝前、y 朝左、z 朝上（REP-103）
    x_ = this->declare_parameter<double>("x", 0.35);            // 前 0.35 m
    y_ = this->declare_parameter<double>("y", 0.0);             // 左右居中
    z_ = this->declare_parameter<double>("z", 0.18);            // 高 0.18 m

    // 旋转用弧度。向下倾斜 10° = 10 * pi / 180 = 0.174533 rad，
    // 绕 +y 轴转正角，laser 的 z 轴向前倾，扫描平面就向下压 10°。
    roll_ = this->declare_parameter<double>("roll", 0.0);
    pitch_ = this->declare_parameter<double>("pitch", 0.174533);
    yaw_ = this->declare_parameter<double>("yaw", 0.0);

    // 边是"父 -> 子"：父 base_link，子 laser。写反了整棵树就反过来长。
    parent_frame_ = this->declare_parameter<std::string>("parent_frame", "base_link");
    child_frame_ = this->declare_parameter<std::string>("child_frame", "laser");

    // ---- 2. 广播对象：这一行就是 /tf_static 的 publisher ------------
    broadcaster_ = std::make_shared<tf2_ros::StaticTransformBroadcaster>(this);

    // ---- 3. 组织一条 TransformStamped 并发出去（静态边发一次就够） --
    publish_static_tf();
  }

private:
  void publish_static_tf()
  {
    geometry_msgs::msg::TransformStamped t;

    // 静态边的时间戳其实不会被用到：tf2 里静态数据对所有时刻都成立。
    // 但字段还是得填，写 this->now() 即可。
    t.header.stamp = this->now();

    t.header.frame_id = parent_frame_;   // 父坐标系：从哪
    t.child_frame_id = child_frame_;     // 子坐标系：到哪

    // 平移，单位米
    t.transform.translation.x = x_;
    t.transform.translation.y = y_;
    t.transform.translation.z = z_;

    // 旋转必须是四元数，不能直接填欧拉角：先用 setRPY 转一次。
    // 注意 setRPY 的参数顺序是 (roll, pitch, yaw)，
    // 所以 10° 的俯仰写在第二个参数上，这就是作业里 q.setRPY(0, 0.1745, 0)。
    tf2::Quaternion q;
    q.setRPY(roll_, pitch_, yaw_);
    q.normalize();                       // 浮点累加后保证是单位四元数

    t.transform.rotation.x = q.x();
    t.transform.rotation.y = q.y();
    t.transform.rotation.z = q.z();
    t.transform.rotation.w = q.w();

    broadcaster_->sendTransform(t);

    RCLCPP_INFO(
      this->get_logger(),
      "静态 TF %s -> %s  平移=(%.2f, %.2f, %.2f)  旋转=(%.4f, %.4f, %.4f, %.4f)",
      parent_frame_.c_str(), child_frame_.c_str(),
      t.transform.translation.x, t.transform.translation.y, t.transform.translation.z,
      t.transform.rotation.x, t.transform.rotation.y,
      t.transform.rotation.z, t.transform.rotation.w);
  }

  double x_{0.0}, y_{0.0}, z_{0.0};
  double roll_{0.0}, pitch_{0.0}, yaw_{0.0};
  std::string parent_frame_;
  std::string child_frame_;

  std::shared_ptr<tf2_ros::StaticTransformBroadcaster> broadcaster_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  // spin 不是为了再发，而是为了让进程和 DDS writer 一直活着：
  // /tf_static 是 transient_local，节点活着，后启动的 tf2_echo / RViz 才能补收到。
  rclcpp::spin(std::make_shared<StaticTfBroadcaster>());

  rclcpp::shutdown();
  return 0;
}
