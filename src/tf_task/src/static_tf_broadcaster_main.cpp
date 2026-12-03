// 第 1 题的可执行入口：这里只负责起进程，业务全在 tf_task::StaticTfBroadcaster 里。
// 拆成单独文件的好处：别的程序/测试可以直接用那个类，不必包含 main()。

#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "tf_task/static_tf_broadcaster.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  // spin 不是为了再发，而是让进程和 DDS writer 一直活着：
  // /tf_static 是 transient_local，节点活着，后启动的 tf2_echo / RViz 才能补收到。
  rclcpp::spin(std::make_shared<tf_task::StaticTfBroadcaster>());

  rclcpp::shutdown();
  return 0;
}
