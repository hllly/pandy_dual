// 作者: hll（联系: 1757853547@qq.com）
// 功能: CHOMP 规划节点入口，初始化并运行事件循环
#include "chomp_constrained_planner/core.hpp"
int main(int argc, char** argv){
  rclcpp::init(argc, argv);
  auto n = std::make_shared<chmp::Node>(); // 创建规划节点
  rclcpp::spin(n);
  rclcpp::shutdown();
  return 0;
}
