// 作者: pj（联系: 1757853547@qq.com）
// 功能: 可变阻抗控制器入口
#include "variable_compliance_controller/base.hpp"
int main(int argc, char** argv){
  rclcpp::init(argc, argv);
  auto node = std::make_shared<cc::ControllerNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
