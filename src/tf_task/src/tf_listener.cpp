// =====================================================================
//  第 3 题 · TF 监听器
//
//  任务：每 1 s 打印一次"从 base_link 到 laser"的平移和旋转。
//        先启动第 1 题的 static_tf_broadcaster，再启动本节点。
//
//  ★ 分清 source 和 target（作业专门强调这一点）：
//
//    tf2 的查询接口是
//        buffer_->lookupTransform(target_frame, source_frame, time)
//
//    - target_frame：参考系，结果表示在它里面。这里是 base_link。
//    - source_frame：被表达的那个系，也就是"谁的位置"。这里是 laser。
//
//    所以"从 base_link 到 laser"= laser 在 base_link 下在哪，写成
//        lookupTransform("base_link", "laser", now())
//    得到 (0.35, 0.00, 0.18)。
//
//    两个参数写反了（lookupTransform("laser", "base_link")）不会报错，
//    但拿到的是"base_link 在 laser 下"的位姿，也就是这条边的逆：
//    平移约 (-0.31, 0.00, -0.24)，四元数 y 分量反号 —— 数值全错。
//    命令行同理：ros2 run tf2_ros tf2_echo base_link laser
//    第一个参数是参考系(target)，第二个是待查的系(source)。
//
//  编译：colcon build --packages-select tf_task
//  运行：先 ros2 run tf_task static_tf_broadcaster，再 ros2 run tf_task tf_listener
// =====================================================================

#include <functional>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "tf2/exceptions.h"                     // tf2::TransformException
#include "tf2_ros/buffer.h"                     // 缓存：所有已知的边
#include "tf2_ros/transform_listener.h"         // 订阅 /tf 与 /tf_static，往 buffer 里灌数据

using namespace std::chrono_literals;

class TfListener : public rclcpp::Node
{
public:
  TfListener()
  : Node("tf_listener")
  {
    // 默认就是作业要求的那条边：laser 相对 base_link
    // target_frame = 参考系（结果表示在它里面）
    target_frame_ = this->declare_parameter<std::string>("target_frame", "base_link");
    // source_frame = 被表达的系（谁的位置）
    source_frame_ = this->declare_parameter<std::string>("source_frame", "laser");

    // 1) 先建 buffer（存"一段时间的位姿历史"）
    buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());

    // 2) 再把 buffer 交给 listener：它会在后台订阅 /tf 和 /tf_static，
    //    收到一条就往 buffer 里塞一条，我们不用自己订阅话题。
    listener_ = std::make_shared<tf2_ros::TransformListener>(*buffer_);

    // 3) 每 1 s 查一次并打印
    timer_ = this->create_wall_timer(
      1s, std::bind(&TfListener::on_timer, this));

    RCLCPP_INFO(
      this->get_logger(), "监听 %s <- %s，每 1 s 打印一次",
      target_frame_.c_str(), source_frame_.c_str());
  }

private:
  void on_timer()
  {
    try {
      // lookupTransform(target, source, time)
      //   target = base_link（参考系）
      //   source = laser（被表达的系）
      // 时间传 now()。静态边对任何时刻都成立；如果查的是动态边，
      // 传 now() 就是在问"此刻 laser 相对 base_link 在哪"。
      geometry_msgs::msg::TransformStamped tf =
        buffer_->lookupTransform(target_frame_, source_frame_, this->now());

      const auto & t = tf.transform.translation;   // 平移
      const auto & r = tf.transform.rotation;      // 旋转（四元数 x y z w）

      RCLCPP_INFO(
        this->get_logger(),
        "%s <- %s | 平移: %.2f %.2f %.2f | 旋转(xyzw): %.2f %.2f %.2f %.2f",
        target_frame_.c_str(), source_frame_.c_str(),
        t.x, t.y, t.z, r.x, r.y, r.z, r.w);
    } catch (const tf2::TransformException & ex) {
      // 广播还没启动 / 帧名写错 / 时间对不上，都走这里。
      // 这是"查询失败"，不是崩溃，打印警告继续等下一秒。
      RCLCPP_WARN(this->get_logger(), "查询失败：%s", ex.what());
    }
  }

  std::string target_frame_;
  std::string source_frame_;

  std::shared_ptr<tf2_ros::Buffer> buffer_;
  std::shared_ptr<tf2_ros::TransformListener> listener_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TfListener>());
  rclcpp::shutdown();
  return 0;
}
