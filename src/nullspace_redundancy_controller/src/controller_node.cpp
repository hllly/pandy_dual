// 作者: hll（联系: 1757853547@qq.com）
// 功能: 零空间冗余控制器入口
#include "nullspace_redundancy_controller/base.hpp"
int main(int argc, char** argv){
  rclcpp::init(argc, argv);
  auto node = std::make_shared<oscn::ControllerNode>(); // 启动控制节点
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
