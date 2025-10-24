// 作者: hll（联系: 1757853547@qq.com）
// 功能: MoveIt 速度缩放规划器节点入口
#include "moveit_speed_scaling_planner/planner.hpp"
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

using std::placeholders::_1;

namespace mssp {

PlannerNode::PlannerNode() : rclcpp::Node("moveit_speed_scaling_planner"){
  // 声明并读取参数
  this->declare_parameter("group_name", group_name_);
  this->declare_parameter("ee_link", ee_link_);
  this->declare_parameter("base_frame", base_frame_);
  this->declare_parameter("plan_velocity_scale", plan_velocity_scale_);
  this->declare_parameter("plan_accel_scale", plan_accel_scale_);
  this->declare_parameter("online_vmin", online_vmin_);
  this->declare_parameter("d_slow", d_slow_);
  this->declare_parameter("d_stop", d_stop_);
  this->declare_parameter("stream_dt", stream_dt_);
  this->declare_parameter("window_points", window_points_);
  this->get_parameter("group_name", group_name_);
  this->get_parameter("ee_link", ee_link_);
  this->get_parameter("base_frame", base_frame_);
  this->get_parameter("plan_velocity_scale", plan_velocity_scale_);
  this->get_parameter("plan_accel_scale", plan_accel_scale_);
  this->get_parameter("online_vmin", online_vmin_);
  this->get_parameter("d_slow", d_slow_);
  this->get_parameter("d_stop", d_stop_);
  this->get_parameter("stream_dt", stream_dt_);
  this->get_parameter("window_points", window_points_);

  // 初始化 MoveGroupInterface
  mgi_ = std::make_shared<moveit::planning_interface::MoveGroupInterface>(shared_from_this(), group_name_);
  if (!ee_link_.empty()) mgi_->setEndEffectorLink(ee_link_);
  mgi_->setPlanningTime(3.0);
  mgi_->setMaxVelocityScalingFactor(plan_velocity_scale_);
  mgi_->setMaxAccelerationScalingFactor(plan_accel_scale_);

  robot_model_ = mgi_->getRobotModel();
  jmg_ = robot_model_->getJointModelGroup(group_name_);
  joint_names_ = jmg_->getVariableNames();

  // 规划场景监视器
  psm_ = std::make_shared<planning_scene_monitor::PlanningSceneMonitor>(shared_from_this(), robot_model_, "robot_description");
  if (psm_->getPlanningScene()){
    psm_->startStateMonitor("/joint_states");
    psm_->startSceneMonitor();
    psm_->startWorldGeometryMonitor();
  }else{
    RCLCPP_WARN(get_logger(), "PlanningSceneMonitor not ready; distance scaling will be disabled.");
  }

  // 输入输出接口
  sub_pose_ = this->create_subscription<geometry_msgs::msg::PoseStamped>("~pose_target", 10, std::bind(&PlannerNode::on_pose_target, this, _1));
  sub_joint_target_ = this->create_subscription<sensor_msgs::msg::JointState>("~joint_target", 10, std::bind(&PlannerNode::on_joint_target, this, _1));
  pub_scale_dbg_ = this->create_publisher<std_msgs::msg::Float64>("~scale_debug", 10);
  srv_stop_ = this->create_service<std_srvs::srv::Trigger>("~stop",
    [this](auto, auto res){ this->stop_streaming(); res->success=true; res->message="stopped"; });
  srv_cancel_ = this->create_service<std_srvs::srv::Trigger>("~cancel",
    [this](auto, auto res){ this->stop_streaming(); have_plan_=false; res->success=true; res->message="canceled"; });

  fjt_client_ = rclcpp_action::create_client<FJT>(this, "/joint_trajectory_controller/follow_joint_trajectory");

  timer_stream_ = this->create_wall_timer(std::chrono::duration<double>(stream_dt_), std::bind(&PlannerNode::stream_loop, this));

  RCLCPP_INFO(get_logger(), "MoveIt Speed-Scaling Planner ready. group=%s, ee_link=%s", group_name_.c_str(), ee_link_.c_str());
}

PlannerNode::~PlannerNode(){
  stop_streaming();
}

void PlannerNode::on_pose_target(const geometry_msgs::msg::PoseStamped::SharedPtr msg){
  trajectory_msgs::msg::JointTrajectory traj;
  if (plan_to_pose(*msg, traj)){
    std::scoped_lock lk(mtx_);
    planned_traj_ = traj;
    have_plan_ = true; streaming_ = true; cursor_idx_ = 0;
    stream_start_ = now();
    last_send_ = rclcpp::Time(0,0,get_clock()->get_clock_type());
    RCLCPP_INFO(get_logger(), "Planned to pose. Traj points = %zu", planned_traj_.points.size());
  }else{
    RCLCPP_WARN(get_logger(), "Plan to pose failed.");
  }
}

void PlannerNode::on_joint_target(const sensor_msgs::msg::JointState::SharedPtr msg){
  // 将关节顺序映射到规划组顺序
  std::vector<double> q_goal(joint_names_.size(), 0.0);
  for (size_t i=0;i<msg->name.size(); ++i){
    auto it = std::find(joint_names_.begin(), joint_names_.end(), msg->name[i]);
    if (it==joint_names_.end()) continue;
    size_t k = std::distance(joint_names_.begin(), it);
    if (i<msg->position.size()) q_goal[k] = msg->position[i];
  }
  trajectory_msgs::msg::JointTrajectory traj;
  if (plan_to_joints(q_goal, traj)){
    std::scoped_lock lk(mtx_);
    planned_traj_ = traj;
    have_plan_ = true; streaming_ = true; cursor_idx_ = 0;
    stream_start_ = now();
    last_send_ = rclcpp::Time(0,0,get_clock()->get_clock_type());
    RCLCPP_INFO(get_logger(), "Planned to joints. Traj points = %zu", planned_traj_.points.size());
  }else{
    RCLCPP_WARN(get_logger(), "Plan to joints failed.");
  }
}

bool PlannerNode::plan_to_pose(const geometry_msgs::msg::PoseStamped& target, trajectory_msgs::msg::JointTrajectory& out){
  mgi_->setPoseTarget(target);
  moveit::planning_interface::MoveGroupInterface::Plan plan;
  auto ok = (mgi_->plan(plan) == moveit::planning_interface::MoveItErrorCode::SUCCESS);
  if (!ok) return false;

  // 使用 TOTG 进行时间参数化以获得更平滑的速度/加速度限制
  robot_trajectory::RobotTrajectory rt(robot_model_, group_name_);
  rt.setRobotTrajectoryMsg(mgi_->getCurrentState(), plan.trajectory_);
  trajectory_processing::TimeOptimalTrajectoryGeneration totg;
  totg.computeTimeStamps(rt, plan_velocity_scale_, plan_accel_scale_);

  rt.getRobotTrajectoryMsg(plan.trajectory_);
  out = plan.trajectory_.joint_trajectory;
  return true;
}

bool PlannerNode::plan_to_joints(const std::vector<double>& q_goal, trajectory_msgs::msg::JointTrajectory& out){
  mgi_->setJointValueTarget(q_goal);
  moveit::planning_interface::MoveGroupInterface::Plan plan;
  auto ok = (mgi_->plan(plan) == moveit::planning_interface::MoveItErrorCode::SUCCESS);
  if (!ok) return false;

  robot_trajectory::RobotTrajectory rt(robot_model_, group_name_);
  rt.setRobotTrajectoryMsg(mgi_->getCurrentState(), plan.trajectory_);
  trajectory_processing::TimeOptimalTrajectoryGeneration totg;
  totg.computeTimeStamps(rt, plan_velocity_scale_, plan_accel_scale_);
  rt.getRobotTrajectoryMsg(plan.trajectory_);
  out = plan.trajectory_.joint_trajectory;
  return true;
}

double PlannerNode::compute_min_distance(){
  if (!psm_ || !psm_->getPlanningScene()) return 1e6;
  planning_scene_monitor::LockedPlanningSceneRO scene(psm_);
  const planning_scene::PlanningSceneConstPtr& sc = scene;
  collision_detection::DistanceRequest req;
  collision_detection::DistanceResult res;
  req.type = collision_detection::DistanceRequestType::SINGLE; // 计算最近距离
  req.enable_signed_distance = false;
  req.enable_nearest_points = false;
  req.group_name = group_name_;
  sc->getCollisionEnv()->distanceRobot(req, res, sc->getCurrentState(), sc->getAllowedCollisionMatrix());
  if (res.distance > 0.0) return res.distance;
  // 若 API 不兼容则返回回退值
  return 1e6;
}

double PlannerNode::compute_scale_from_distance(double d) const{
  // 将距离映射为区间 [online_vmin_, 1] 内的缩放系数，采用分段线性关系
  if (d <= d_stop_) return 0.0;
  if (d >= d_slow_) return 1.0;
  double s = (d - d_stop_) / (d_slow_ - d_stop_);
  s = std::max(online_vmin_, std::min(1.0, s));
  return s;
}

bool PlannerNode::ensure_fjt_client(){
  if (!fjt_client_->wait_for_action_server(std::chrono::seconds(1))){
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Waiting for FollowJointTrajectory action server...");
    return false;
  }
  return true;
}

bool PlannerNode::send_goal(const trajectory_msgs::msg::JointTrajectory& traj){
  if (!ensure_fjt_client()) return false;
  auto goal = FJT::Goal();
  goal.trajectory = traj;
  auto gh_future = fjt_client_->async_send_goal(goal);
  (void)gh_future; // 单向发送，后续的新目标会自动抢占
  return true;
}

bool PlannerNode::send_window_scaled(double scale){
  if (!have_plan_) return false;
  if (planned_traj_.points.empty()) return false;
  // 从 cursor_idx_ 开始构建轨迹点的滑动窗口
  trajectory_msgs::msg::JointTrajectory window;
  window.joint_names = planned_traj_.joint_names;
  // 以当前时间为参考，对时间增量进行缩放
  rclcpp::Time t0 = now();
  size_t end = std::min(planned_traj_.points.size(), cursor_idx_ + static_cast<size_t>(window_points_));
  if (end <= cursor_idx_) return false;

  // 相对当前时刻重新计算时间戳：dt_scaled = (t_i+1 - t_i) / scale
  // 注意：scale ∈ (0,1]，当 scale=0 表示需要停止（发送保持点）
  if (scale <= 1e-6){
    // 在当前位置发送保持点（近似使用窗口的第一个点）
    window.points.resize(1);
    window.points[0] = planned_traj_.points[cursor_idx_];
    window.points[0].velocities.assign(window.points[0].positions.size(), 0.0);
    window.points[0].accelerations.assign(window.points[0].positions.size(), 0.0);
    window.points[0].time_from_start = rclcpp::Duration::from_seconds(stream_dt_);
    return send_goal(window);
  }

  rclcpp::Duration acc_time(0,0);
  for (size_t i=cursor_idx_; i<end; ++i){
    auto p = planned_traj_.points[i];
    if (i>0){
      double dt = (planned_traj_.points[i].time_from_start - planned_traj_.points[i-1].time_from_start).seconds();
      double dt_scaled = dt / scale;
      acc_time = acc_time + rclcpp::Duration::from_seconds(dt_scaled);
    }else{
      acc_time = rclcpp::Duration::from_seconds(0.0);
    }
    p.time_from_start = acc_time;
    // 按缩放系数调整速度与加速度
    if (!p.velocities.empty()){
      for (auto& v : p.velocities) v *= scale;
    }
    if (!p.accelerations.empty()){
      for (auto& a : p.accelerations) a *= (scale*scale);
    }
    window.points.push_back(p);
  }
  return send_goal(window);
}

void PlannerNode::stream_loop(){
  std::scoped_lock lk(mtx_);
  if (!streaming_ || !have_plan_) return;
  double d = compute_min_distance();
  double scale = compute_scale_from_distance(d);
  std_msgs::msg::Float64 s; s.data = scale; pub_scale_dbg_->publish(s);

  // 根据原始时间消耗与缩放系数估算游标推进
  rclcpp::Time nowt = now();
  if (last_send_.nanoseconds() == 0) last_send_ = nowt;
  // 下发当前窗口轨迹
  if (!send_window_scaled(scale)){
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Failed to send scaled window.");
  }
  last_send_ = nowt;

  // 保守地推进游标
  // 当缩放系数较小时放慢推进节奏，这里按刻度推进少量轨迹点
  size_t advance = (scale <= 1e-6) ? 0 : std::max<size_t>(1, static_cast<size_t>(window_points_ * scale * 0.2));
  cursor_idx_ = std::min(planned_traj_.points.size()-1, cursor_idx_ + advance);

  if (cursor_idx_ >= planned_traj_.points.size()-1){
    streaming_ = false; have_plan_ = false;
    RCLCPP_INFO(get_logger(), "Execution finished.");
  }
}

void PlannerNode::stop_streaming(){
  streaming_ = false;
}

} // 命名空间 mssp 结束

int main(int argc, char** argv){
  rclcpp::init(argc, argv);
  auto node = std::make_shared<mssp::PlannerNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
