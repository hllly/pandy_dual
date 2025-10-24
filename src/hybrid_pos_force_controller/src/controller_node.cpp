// 作者: pj（联系: 1757853547@qq.com）
// 功能: 混合位置/力控制器入口
#include "hybrid_pos_force_controller/base.hpp"
int main(int argc, char** argv){
  rclcpp::init(argc, argv);
  auto node = std::make_shared<cc::ControllerNode>(); // 启动控制节点
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
