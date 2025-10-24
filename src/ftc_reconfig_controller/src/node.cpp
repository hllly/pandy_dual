// 作者: pj（联系: 1757853547@qq.com）
// 功能: 容错重构控制器入口，启动 ROS 事件循环
#include "ftc_reconfig_controller/common.hpp"
int main(int argc, char** argv){
  rclcpp::init(argc, argv);
  auto n = std::make_shared<ftc_reconfig_controller::Node>(); // 构建控制节点
  rclcpp::spin(n);
  rclcpp::shutdown();
  return 0;
}
