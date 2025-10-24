// 作者: hll（联系: 1757853547@qq.com）
// 功能: ADRC 控制器入口文件，启动 ROS 事件循环
#include "adrc_eso_controller/controller.hpp"
int main(int argc, char** argv){
  rclcpp::init(argc, argv);
  auto node = std::make_shared<core::ControllerNode>(); // 创建控制节点
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
