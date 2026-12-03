// 第 2 题的可执行入口（业务在 tf_task::DynamicTfBroadcaster 里）

#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "tf_task/dynamic_tf_broadcaster.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<tf_task::DynamicTfBroadcaster>());
  rclcpp::shutdown();
  return 0;
}
