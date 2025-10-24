// 作者: hll（联系: 1757853547@qq.com）
// 功能: RTA 监督节点入口
#include "rta_supervisor/common.hpp"
int main(int argc, char** argv){
  rclcpp::init(argc, argv);
  auto n = std::make_shared<rta_supervisor::Node>(); // 启动监督节点
  rclcpp::spin(n);
  rclcpp::shutdown();
  return 0;
}
