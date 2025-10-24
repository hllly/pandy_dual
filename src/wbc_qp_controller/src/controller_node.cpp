// 作者: hll（联系: 1757853547@qq.com）
// 功能: 全身 QP 控制器入口
#include "wbc_qp_controller/base.hpp"
int main(int argc, char** argv){
  rclcpp::init(argc, argv);
  auto node = std::make_shared<oscn::ControllerNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
