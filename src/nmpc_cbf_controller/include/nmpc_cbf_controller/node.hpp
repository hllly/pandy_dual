// 作者: hll（联系: 1757853547@qq.com）
// 功能: ROS2 节点封装层，管理订阅与 NMPC+CBF 控制器的对接
#pragma once
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>
#include "nmpc_cbf_controller/core.hpp"

namespace nmpc {

// 控制节点类，负责读取状态、下发速度命令与配置服务
class Node : public rclcpp::Node {
public:
  Node();

private:
  // 订阅/发布/服务句柄
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub_js_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr sub_pose_;
  rclcpp::Subscription<trajectory_msgs::msg::JointTrajectory>::SharedPtr sub_traj_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr pub_qdot_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_enable_cbf_, srv_disable_cbf_;

  // 控制器核心实例与配置缓存
  nmpc::Controller ctl_;
  nmpc::Config cfg_;
  std::vector<double> q_, dq_;
  std::vector<std::string> order_;

  // 参数缓存（链路名称、话题等）
  std::string base_link_{"base_link"}, tip_link_{"tool0"};
  std::string state_topic_{"/joint_states"};
  std::string vel_topic_{"/joint_group_vel_controller/commands"};
  std::string traj_topic_{"/joint_trajectory"};
  double dt_{0.01};

  // 回调函数：状态、姿态、轨迹以及主循环
  void on_js(const sensor_msgs::msg::JointState::SharedPtr msg);
  void on_pose(const geometry_msgs::msg::PoseStamped::SharedPtr msg);
  void on_traj(const trajectory_msgs::msg::JointTrajectory::SharedPtr msg);
  void loop();

  // 参数读取工具，自动补齐向量长度
  std::vector<double> param_vec(const std::string& name, size_t n, double def);
};

} // 命名空间 nmpc 结束
