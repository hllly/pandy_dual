// 作者: hll（联系: 1757853547@qq.com）
// 功能: LPV 增益调度控制节点入口
#include "lpv_gain_scheduled_controller/common.hpp"
int main(int argc, char** argv){
  rclcpp::init(argc, argv);
  auto n = std::make_shared<lpv_gain_scheduled_controller::Node>(); // 启动控制节点
  rclcpp::spin(n);
  rclcpp::shutdown();
  return 0;
}
