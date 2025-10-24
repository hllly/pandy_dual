// 作者: hll（联系: 1757853547@qq.com）
// 功能: Cosserat MPC 控制节点入口
#include "cosserat_mpc_controller/core.hpp"
int main(int argc, char** argv){
  rclcpp::init(argc, argv);
  auto n = std::make_shared<cosserat_mpc_controller::Node>(); // 启动控制节点
  rclcpp::spin(n);
  rclcpp::shutdown();
  return 0;
}
