// 作者: hll（联系: 1757853547@qq.com）
// 功能: 在线速度缩放节点入口
#include "online_velocity_scaler/core.hpp"
int main(int argc, char** argv){
  rclcpp::init(argc, argv);
  auto n = std::make_shared<ovs::Node>();
  rclcpp::spin(n);
  rclcpp::shutdown();
  return 0;
}
