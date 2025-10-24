// 作者: hll（联系: 1757853547@qq.com）
// 功能: 逆动力学 PD Ruckig 控制节点（纯 ROS 节点版本）
#pragma once
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>
#include <control_msgs/action/follow_joint_trajectory.hpp>
#include <std_srvs/srv/trigger.hpp>
#include "invdyn_pd_ruckig/invdyn_core.hpp"

namespace invdynpd {

class InvDynNode : public rclcpp::Node {
public:
  using FJT = control_msgs::action::FollowJointTrajectory;
  using GoalHandleFJT = rclcpp_action::ServerGoalHandle<FJT>;

  InvDynNode();

private:
  // ROS 接口
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub_js_;
  rclcpp::Subscription<trajectory_msgs::msg::JointTrajectory>::SharedPtr sub_traj_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr pub_tau_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_estop_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_resume_;
  rclcpp_action::Server<FJT>::SharedPtr act_fjt_;
  rclcpp::TimerBase::SharedPtr timer_;

  // 控制核心
  InvDynCore core_;
  double dt_{0.002};
  std::string base_link_{"base_link"}, tip_link_{"tool0"};
  std::string effort_topic_{"/torque_cmd"};
  std::string state_topic_{"/joint_states"};
  std::string traj_topic_{"/joint_trajectory"};

  // 参数缓存
  std::vector<double> kp_, kd_;
  Limits limits_;
  std::vector<double> torque_limit_;

  // 状态缓存
  std::vector<double> q_, dq_;

  // 辅助函数
  void on_joint_state(const sensor_msgs::msg::JointState::SharedPtr msg);
  void on_trajectory(const trajectory_msgs::msg::JointTrajectory::SharedPtr msg);
  rclcpp_action::GoalResponse on_goal(const rclcpp_action::GoalUUID &,
                                      std::shared_ptr<const FJT::Goal> goal);
  rclcpp_action::CancelResponse on_cancel(const std::shared_ptr<GoalHandleFJT> goal_handle);
  void on_accepted(const std::shared_ptr<GoalHandleFJT> goal_handle);

  void control_loop();

  std::vector<double> get_vec_param(const std::string &name, size_t n, double def);
};

} // 命名空间 invdynpd 结束
