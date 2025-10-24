// 作者: pj（联系: 1757853547@qq.com）
// 功能: CBF 安全过滤节点入口
#include "cbf_safety_filter/common.hpp"
int main(int argc, char** argv){
  rclcpp::init(argc, argv);
  auto n = std::make_shared<cbf_safety_filter::Node>(); // 构建 CBF 节点实例
  rclcpp::spin(n);
  rclcpp::shutdown();
  return 0;
}
