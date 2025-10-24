// 作者: pj（联系: 1757853547@qq.com）
// 功能: GP 残差补偿节点入口
#include "gp_residual_compensator/common.hpp"
int main(int argc, char** argv){
  rclcpp::init(argc, argv);
  auto n = std::make_shared<gp_residual_compensator::Node>(); // 启动补偿节点
  rclcpp::spin(n);
  rclcpp::shutdown();
  return 0;
}
