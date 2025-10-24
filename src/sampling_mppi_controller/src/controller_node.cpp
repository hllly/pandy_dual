// 作者: hll（联系: 1757853547@qq.com）
// 功能: MPPI 控制器入口文件，创建节点并运行 ROS 循环
#include "sampling_mppi_controller/base.hpp"
int main(int argc, char** argv){
  rclcpp::init(argc, argv);
  auto node = std::make_shared<oc::ControllerNode>(); // 构建控制节点
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
