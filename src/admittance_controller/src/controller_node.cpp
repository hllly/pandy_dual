// 作者: pj（联系: 1757853547@qq.com）
// 功能: Admittance 控制器节点入口，启动 ROS 循环
#include "admittance_controller/base.hpp"
int main(int argc, char** argv){
  rclcpp::init(argc, argv);
  auto node = std::make_shared<cc::ControllerNode>(); // 构建控制节点
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
