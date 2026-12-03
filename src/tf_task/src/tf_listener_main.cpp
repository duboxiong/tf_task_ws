// 第 3 题的可执行入口（业务在 tf_task::TfListener 里）

#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "tf_task/tf_listener.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<tf_task::TfListener>());
  rclcpp::shutdown();
  return 0;
}
