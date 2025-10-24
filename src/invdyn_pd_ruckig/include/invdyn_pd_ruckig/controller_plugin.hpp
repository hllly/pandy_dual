// 作者: hll（联系: 1757853547@qq.com）
// 功能: 逆动力学 PD Ruckig 控制器 ROS2 插件
#pragma once
#include <controller_interface/controller_interface.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <control_msgs/action/follow_joint_trajectory.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>
#include "invdyn_pd_ruckig/invdyn_core.hpp"

namespace invdynpd {

class InvDynController : public controller_interface::ControllerInterface {
public:
  controller_interface::CallbackReturn on_init() override;
  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;
  controller_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::return_type update(const rclcpp::Time& time, const rclcpp::Duration& period) override;

private:
  using FJT = control_msgs::action::FollowJointTrajectory;
  using GoalHandleFJT = rclcpp_action::ServerGoalHandle<FJT>;

  // Effort 命令接口
  std::vector<hardware_interface::LoanedCommandInterface> effort_if_;

  // 状态接口（位置/速度）
  std::vector<hardware_interface::LoanedStateInterface> pos_if_, vel_if_;

  // 控制核心
  InvDynCore core_;
  double dt_{0.002};
  std::string base_link_{"base_link"}, tip_link_{"tool0"};
  std::vector<double> kp_, kd_, torque_limit_;
  Limits limits_;

  // Action 与话题交互
  rclcpp_action::Server<FJT>::SharedPtr act_fjt_;
  rclcpp::Subscription<trajectory_msgs::msg::Joint_trajectory>::SharedPtr sub_dummy_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_estop_, srv_resume_;

  // 内部辅助方法
  void accept_traj(const trajectory_msgs::msg::JointTrajectory& traj);
  rclcpp_action::GoalResponse on_goal(const rclcpp_action::GoalUUID &,
                                      std::shared_ptr<const FJT::Goal> goal);
  rclcpp_action::CancelResponse on_cancel(const std::shared_ptr<GoalHandleFJT> goal_handle);
  void on_accepted(const std::shared_ptr<GoalHandleFJT> goal_handle);
};

} // 命名空间 invdynpd 结束
