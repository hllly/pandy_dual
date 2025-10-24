// 作者: hll（联系: 1757853547@qq.com）
// 功能: MoveIt 速度缩放规划器头文件
#pragma once
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>
#include <control_msgs/action/follow_joint_trajectory.hpp>

#include <moveit/planning_scene_monitor/planning_scene_monitor.h>
#include <moveit/planning_scene/planning_scene.h>
#include <moveit/planning_pipeline/planning_pipeline.h>
#include <moveit/robot_state/robot_state.h>
#include <moveit/robot_model_loader/robot_model_loader.h>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/trajectory_processing/time_optimal_trajectory_generation.h>
#include <moveit_msgs/msg/motion_plan_request.hpp>
#include <moveit_msgs/msg/motion_plan_response.hpp>

#include <mutex>
#include <thread>
#include <optional>

namespace mssp {

class PlannerNode : public rclcpp::Node {
public:
  using FJT = control_msgs::action::FollowJointTrajectory;
  using GoalHandleFJT = rclcpp_action::ClientGoalHandle<FJT>;

  PlannerNode();
  ~PlannerNode();

private:
  // --- Parameters ---
  std::string group_name_{"manipulator"};
  std::string ee_link_{""};
  std::string base_frame_{"world"};
  double plan_velocity_scale_{0.5};
  double plan_accel_scale_{0.5};
  double online_vmin_{0.1};
  double d_slow_{0.20}; // 开始减速的距离（米）
  double d_stop_{0.05}; // 强制停车距离（米）
  double stream_dt_{0.02}; // 流式发送周期（秒）
  int window_points_{50};

  // --- MoveIt ---
  std::shared_ptr<moveit::planning_interface::MoveGroupInterface> mgi_;
  planning_scene_monitor::PlanningSceneMonitorPtr psm_;
  moveit::core::RobotModelConstPtr robot_model_;
  moveit::core::JointModelGroup const* jmg_{nullptr};

  // --- ROS IO ---
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr sub_pose_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub_joint_target_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pub_scale_dbg_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_stop_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_cancel_;
  rclcpp_action::Client<FJT>::SharedPtr fjt_client_;
  rclcpp::TimerBase::SharedPtr timer_stream_;

  // --- Execution state ---
  std::mutex mtx_;
  trajectory_msgs::msg::Joint_trajectory planned_traj_;
  std::vector<std::string> joint_names_;
  bool have_plan_{false};
  bool streaming_{false};
  rclcpp::Time stream_start_;
  rclcpp::Time last_send_;
  size_t cursor_idx_{0}; // 规划轨迹中的索引位置

  // --- Helpers ---
  void on_pose_target(const geometry_msgs::msg::PoseStamped::SharedPtr msg);
  void on_joint_target(const sensor_msgs::msg::JointState::SharedPtr msg);
  void stream_loop();
  void stop_streaming();
  bool plan_to_pose(const geometry_msgs::msg::PoseStamped& target, trajectory_msgs::msg::JointTrajectory& out);
  bool plan_to_joints(const std::vector<double>& q_goal, trajectory_msgs::msg::JointTrajectory& out);
  double compute_min_distance(); // 计算与场景的最小距离
  double compute_scale_from_distance(double d) const;
  bool send_window_scaled(double scale);

  // 轨迹跟随（FJT）相关辅助函数
  bool ensure_fjt_client();
  bool send_goal(const trajectory_msgs::msg::JointTrajectory& traj);
};

} // 命名空间 mssp 结束
