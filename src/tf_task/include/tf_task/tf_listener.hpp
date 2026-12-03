// =====================================================================
//  第 3 题 · TF 监听器（查 base_link <- laser）
//
//  每 1 s 查一次“laser 相对 base_link 的位姿”并打印。
//
//  ★ lookupTransform(target_frame, source_frame, time) 的参数顺序：
//      target（第一个）= 参考系，结果表示在它里面 —— base_link
//      source（第二个）= 被表达的系，谁的位置 —— laser
//    写反了不报错，只是安静地给出这条边的逆（平移 -0.31 0.00 -0.24）。
//
//  实现见 src/tf_listener.cpp，main() 见 src/tf_listener_main.cpp。
// =====================================================================
#ifndef TF_TASK__TF_LISTENER_HPP_
#define TF_TASK__TF_LISTENER_HPP_

#include <memory>
#include <string>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace tf_task
{

/// 定时查询一对坐标系之间的变换。
///
/// 参数：
///     target_frame      参考系（结果表示在它里面），默认 base_link
///     source_frame      被表达的系，默认 laser
///     print_period_ms   打印周期，默认 1000
class TfListener : public rclcpp::Node
{
public:
  explicit TfListener(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

  /// 查一次 target_frame <- source_frame。
  ///
  /// @param out 查到就写进这里
  /// @return    查到 true；边还没发出来 / 帧名写错等返回 false（只打警告，不抛异常）
  bool try_lookup(geometry_msgs::msg::TransformStamped & out) const;

private:
  void on_timer();

  std::string target_frame_;
  std::string source_frame_;

  std::shared_ptr<tf2_ros::Buffer> buffer_;
  std::shared_ptr<tf2_ros::TransformListener> listener_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace tf_task

#endif  // TF_TASK__TF_LISTENER_HPP_
