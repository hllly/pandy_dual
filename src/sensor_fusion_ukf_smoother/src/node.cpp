// 作者: pj（联系: 1757853547@qq.com）
// 功能: UKF 融合 + 平滑节点入口
#include "sensor_fusion_ukf_smoother/common.hpp"
int main(int argc, char** argv){
  rclcpp::init(argc, argv);
  auto n = std::make_shared<sensor_fusion_ukf_smoother::Node>();
  rclcpp::spin(n);
  rclcpp::shutdown();
  return 0;
}
