// 作者: hll（联系: 1757853547@qq.com）
// 功能: 经济型 MPC 控制节点入口
#include "economic_mpc_controller/base.hpp"
int main(int argc, char** argv){
  rclcpp::init(argc, argv);
  auto node = std::make_shared<oc::ControllerNode>(); // 启动控制节点
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
