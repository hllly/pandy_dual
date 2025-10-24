// 作者: hll（联系: 1757853547@qq.com）
// 功能: 腱张力分配节点入口
#include "tendon_tension_allocator/core.hpp"
int main(int argc, char** argv){
  rclcpp::init(argc, argv);
  auto n = std::make_shared<tendon_tension_allocator::Node>(); // 启动分配节点
  rclcpp::spin(n);
  rclcpp::shutdown();
  return 0;
}
