// 作者: hll（联系: 1757853547@qq.com）
// 功能: BOCPD 异常监控节点入口
#include "anomaly_bocpd_monitor/common.hpp"
int main(int argc, char** argv){
  rclcpp::init(argc, argv);
  auto n = std::make_shared<anomaly_bocpd_monitor::Node>();
  rclcpp::spin(n);
  rclcpp::shutdown();
  return 0;
}
