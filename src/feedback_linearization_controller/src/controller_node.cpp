// 作者: hll（联系: 1757853547@qq.com）
// 功能: 反馈线性化控制器入口
#include "feedback_linearization_controller/controller.hpp"
int main(int argc, char** argv){
  rclcpp::init(argc, argv);
  auto node = std::make_shared<core::ControllerNode>(); // 创建控制节点
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
