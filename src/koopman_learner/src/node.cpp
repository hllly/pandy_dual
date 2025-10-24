// 作者: hll（联系: 1757853547@qq.com）
// 功能: Koopman 学习节点入口
#include "koopman_learner/common.hpp"
int main(int argc, char** argv){
  rclcpp::init(argc, argv);
  auto n = std::make_shared<koopman_learner::Node>(); // 启动学习节点
  rclcpp::spin(n);
  rclcpp::shutdown();
  return 0;
}
