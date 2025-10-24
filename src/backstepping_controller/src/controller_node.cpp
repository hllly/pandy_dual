// 作者: pj（联系: 1757853547@qq.com）
// 功能: Backstepping 控制器入口，启动 ROS 事件循环
#include "backstepping_controller/controller.hpp"
int main(int argc, char** argv){
  rclcpp::init(argc, argv);
  auto node = std::make_shared<core::ControllerNode>(); // 创建控制节点实例
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
