// 作者: hll（联系: 1757853547@qq.com）
// 功能: 动力学参数辨识节点入口
#include "dyn_param_id/common.hpp"
int main(int argc, char** argv){
  rclcpp::init(argc, argv);
  auto n = std::make_shared<dyn_param_id::Node>();
  rclcpp::spin(n);
  rclcpp::shutdown();
  return 0;
}
