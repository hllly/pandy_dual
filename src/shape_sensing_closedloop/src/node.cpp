// 作者: hll（联系: 1757853547@qq.com）
// 功能: 形状感知闭环控制节点入口
#include "shape_sensing_closedloop/core.hpp"
int main(int argc, char** argv){
  rclcpp::init(argc, argv);
  auto n = std::make_shared<shape_sensing_closedloop::Node>();
  rclcpp::spin(n);
  rclcpp::shutdown();
  return 0;
}
