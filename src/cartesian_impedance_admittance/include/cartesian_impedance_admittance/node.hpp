// 作者: hll（联系: 1757853547@qq.com）
// 功能: ROS2 节点封装，桥接话题与笛卡尔阻抗/Admittance 核心
#pragma once
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/wrench_stamped.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_srvs/srv/trigger.hpp>
#include "cartesian_impedance_admittance/core.hpp"

namespace cia {

class Node : public rclcpp::Node {
public:
  Node();

private:
  // ROS 订阅/发布/服务句柄
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub_js_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr sub_pose_;
  rclcpp::Subscription<geometry_msgs::msg::WrenchStamped>::SharedPtr sub_wrench_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr pub_tau_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_estop_, srv_hold_;

  // 控制核心实例及基础配置
  cia::Core core_;
  double dt_{0.002};
  std::string base_link_{"base_link"}, tip_link_{"tool0"};
  std::string state_topic_{"/joint_states"};
  std::string wrench_topic_{"/external_wrench"};
  std::string pose_topic_{"/cartesian_target"};
  std::string effort_topic_{"/torque_cmd"};

  // 缓存的关节状态
  std::vector<double> q_, dq_;

  // 回调与工具函数
  void on_js(const sensor_msgs::msg::JointState::SharedPtr msg);
  void on_pose(const geometry_msgs::msg::PoseStamped::SharedPtr msg);
  void on_wrench(const geometry_msgs::msg::WrenchStamped::SharedPtr msg);
  void loop();

  std::vector<double> get_vec(const std::string& name, size_t n, double def);
  cia::Six get_six(const std::string& ns, const cia::Six& def);
};

} // 命名空间 cia 结束
