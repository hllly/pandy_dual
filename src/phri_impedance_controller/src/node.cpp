// 作者: pj（联系: 1757853547@qq.com）
// 功能: PHRI 阻抗控制器入口
#include "phri_impedance_controller/common.hpp"
int main(int argc, char** argv){
  rclcpp::init(argc, argv);
  auto n = std::make_shared<phri_impedance_controller::Node>(); // 启动控制节点
  rclcpp::spin(n);
  rclcpp::shutdown();
  return 0;
}
