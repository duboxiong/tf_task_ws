// 第 3 题 · TF 监听器的实现（声明在 include/tf_task/tf_listener.hpp）

#include "tf_task/tf_listener.hpp"

#include <chrono>
#include <functional>
#include <string>

#include "tf2/exceptions.h"  // tf2::TransformException

using namespace std::chrono_literals;

namespace tf_task
{

TfListener::TfListener(const rclcpp::NodeOptions & options)
: rclcpp::Node("tf_listener", options)
{
  // 默认就是作业要求的那条边：laser 相对 base_link
  // target_frame = 参考系（结果表示在它里面）
  target_frame_ = this->declare_parameter<std::string>("target_frame", "base_link");
  // source_frame = 被表达的系（谁的位置）
  source_frame_ = this->declare_parameter<std::string>("source_frame", "laser");
  const int print_period_ms = this->declare_parameter<int>("print_period_ms", 1000);

  // 1) 先建 buffer（存“一段时间的位姿历史”）
  buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());

  // 2) 再把 buffer 交给 listener：它会在后台订阅 /tf 和 /tf_static，
  //    收到一条就往 buffer 里塞一条，我们不用自己订阅话题。
  listener_ = std::make_shared<tf2_ros::TransformListener>(*buffer_);

  // 3) 按周期查并打印
  timer_ = this->create_wall_timer(
    std::chrono::milliseconds(print_period_ms), std::bind(&TfListener::on_timer, this));

  RCLCPP_INFO(
    this->get_logger(), "监听 %s <- %s，每 %d ms 打印一次",
    target_frame_.c_str(), source_frame_.c_str(), print_period_ms);
}

bool TfListener::try_lookup(geometry_msgs::msg::TransformStamped & out) const
{
  try {
    // lookupTransform(target, source, time)
    //   target = base_link（参考系）
    //   source = laser（被表达的系）
    // 时间传 now()。静态边对任何时刻都成立；如果查的是动态边，
    // 传 now() 就是在问“此刻 laser 相对 base_link 在哪”。
    out = buffer_->lookupTransform(target_frame_, source_frame_, this->now());
    return true;
  } catch (const tf2::TransformException & ex) {
    // 广播还没启动 / 帧名写错 / 时间对不上，都走这里。
    // 这是“查询失败”，不是崩溃：打一条警告，下个周期再试。
    RCLCPP_WARN(this->get_logger(), "查询失败：%s", ex.what());
    return false;
  }
}

void TfListener::on_timer()
{
  geometry_msgs::msg::TransformStamped tf;
  if (!try_lookup(tf)) {
    return;
  }

  const auto & t = tf.transform.translation;  // 平移
  const auto & r = tf.transform.rotation;     // 旋转（四元数 x y z w）

  RCLCPP_INFO(
    this->get_logger(),
    "%s <- %s | 平移: %.2f %.2f %.2f | 旋转(xyzw): %.2f %.2f %.2f %.2f",
    target_frame_.c_str(), source_frame_.c_str(),
    t.x, t.y, t.z, r.x, r.y, r.z, r.w);
}

}  // namespace tf_task
