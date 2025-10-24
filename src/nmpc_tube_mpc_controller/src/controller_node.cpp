// 作者: pj（联系: 1757853547@qq.com）
// 功能: Tube-MPC 控制器入口，创建节点并运行 ROS 事件循环
#include "nmpc_tube_mpc_controller/base.hpp"
int main(int argc, char** argv){
  rclcpp::init(argc, argv);
  auto node = std::make_shared<oc::ControllerNode>(); // 初始化控制节点
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
