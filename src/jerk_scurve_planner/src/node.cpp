// 作者: hll（联系: 1757853547@qq.com）
// 功能: jerk/S 曲线规划节点入口
#include "jerk_scurve_planner/core.hpp"
int main(int argc, char** argv){
  rclcpp::init(argc, argv);
  auto n = std::make_shared<jsk::Node>(); // 启动规划节点
  rclcpp::spin(n);
  rclcpp::shutdown();
  return 0;
}
