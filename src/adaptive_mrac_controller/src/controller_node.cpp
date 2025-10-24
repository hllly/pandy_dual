// 作者: hll（联系: 1757853547@qq.com）
// 功能: MRAC 控制器节点入口，负责初始化并运行 ROS 事件循环
#include "adaptive_mrac_controller/base.hpp"
int main(int argc, char** argv){
  rclcpp::init(argc, argv);
  auto node = std::make_shared<ctrl::ControllerNode>(); // 构建控制节点
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
