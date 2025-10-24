// 作者: hll（联系: 1757853547@qq.com）
// 功能: ILC/重复控制器入口
#include "ilc_repetitive_controller/base.hpp"
int main(int argc, char** argv){
  rclcpp::init(argc, argv);
  auto node = std::make_shared<ctrl::ControllerNode>(); // 启动控制节点
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
