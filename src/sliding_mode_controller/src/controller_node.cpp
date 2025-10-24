// 作者: pj（联系: 1757853547@qq.com）
// 功能: 滑模控制器入口文件，负责初始化节点并执行 ROS 循环
#include "sliding_mode_controller/controller.hpp"
int main(int argc, char** argv){
  rclcpp::init(argc, argv);
  auto node = std::make_shared<core::ControllerNode>(); // 构建控制节点实例
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
