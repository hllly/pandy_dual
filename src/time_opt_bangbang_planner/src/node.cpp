// 作者: hll（联系: 1757853547@qq.com）
// 功能: 时间最优 bang-bang 规划节点入口
#include "time_opt_bangbang_planner/core.hpp"
int main(int argc, char** argv){
  rclcpp::init(argc, argv);
  auto n = std::make_shared<bb::Node>();
  rclcpp::spin(n);
  rclcpp::shutdown();
  return 0;
}
