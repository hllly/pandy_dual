// 作者: hll（联系: 1757853547@qq.com）
// 功能: 逆动力学 PD Ruckig 控制节点实现
#include "invdyn_pd_ruckig/controller_node.hpp"
#include <urdf_parser/urdf_parser.h>

using std::placeholders::_1;
namespace invdynpd {

std::vector<double> InvDynNode::get_vec_param(const std::string &name, size_t n, double def){
  std::vector<double> v;
  if (!this->has_parameter(name)) this->declare_parameter(name);
  v = this->get_parameter(name).as_double_array();
  if (v.empty()) v = std::vector<double>(n, def);
  if (v.size()==1 && n>1) v = std::vector<double>(n, v[0]);
  if (v.size()!=n) { v.resize(n, v.back()); }
  return v;
}

InvDynNode::InvDynNode() : Node("invdyn_pd_ruckig_node")
{
  // 参数配置
  this->declare_parameter("robot_description", std::string(""));
  this->declare_parameter("base_link", base_link_);
  this->declare_parameter("tip_link", tip_link_);
  this->declare_parameter("dt", dt_);
  this->declare_parameter("effort_topic", effort_topic_);
  this->declare_parameter("state_topic", state_topic_);
  this->declare_parameter("traj_topic", traj_topic_);
  this->get_parameter("base_link", base_link_);
  this->get_parameter("tip_link", tip_link_);
  this->get_parameter("dt", dt_);
  this->get_parameter("effort_topic", effort_topic_);
  this->get_parameter("state_topic", state_topic_);
  this->get_parameter("traj_topic", traj_topic_);

  std::string urdf_xml;
  if (!this->get_parameter("robot_description", urdf_xml)) urdf_xml = "";
  if (!core_.init_from_urdf(urdf_xml, base_link_, tip_link_, dt_)){
    throw std::runtime_error("init_from_urdf failed. ensure robot_description with inertias.");
  }
  auto dof = core_.dof();
  kp_ = get_vec_param("kp", dof, 50.0);
  kd_ = get_vec_param("kd", dof, 2.0);
  limits_.vmax = get_vec_param("max_velocity", dof, 1.5);
  limits_.amax = get_vec_param("max_acceleration", dof, 5.0);
  limits_.jmax = get_vec_param("max_jerk", dof, 50.0);
  torque_limit_ = get_vec_param("torque_limit", dof, 100.0);

  core_.set_pid(kp_, kd_);
  core_.set_limits(limits_);
  core_.set_torque_limit(torque_limit_);

  q_.assign(dof, 0.0); dq_.assign(dof, 0.0);

  // ROS 输入输出
  pub_tau_ = this->create_publisher<std_msgs::msg::Float64MultiArray>(effort_topic_, 10);
  sub_js_  = this->create_subscription<sensor_msgs::msg::JointState>(
      state_topic_, 50, std::bind(&InvDynNode::on_joint_state, this, _1));
  sub_traj_= this->create_subscription<trajectory_msgs::msg::JointTrajectory>(
      traj_topic_, 10, std::bind(&InvDynNode::on_trajectory, this, _1));

  srv_estop_ = this->create_service<std_srvs::srv::Trigger>("~estop",
      [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
             std::shared_ptr<std_srvs::srv::Trigger::Response> res){
        core_.estop(); res->success = true; res->message = "e-stop engaged";
      });
  srv_resume_ = this->create_service<std_srvs::srv::Trigger>("~resume",
      [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
             std::shared_ptr<std_srvs::srv::Trigger::Response> res){
        core_.resume(); res->success = true; res->message = "resume";
      });

  // FollowJointTrajectory 动作服务器
  act_fjt_ = rclcpp_action::create_server<FJT>(
    this, "~/follow_joint_trajectory",
    std::bind(&InvDynNode::on_goal, this, std::placeholders::_1, std::placeholders::_2),
    std::bind(&InvDynNode::on_cancel, this, std::placeholders::_1),
    std::bind(&InvDynNode::on_accepted, this, std::placeholders::_1)
  );

  timer_ = this->create_wall_timer(std::chrono::duration<double>(dt_),
                                   std::bind(&InvDynNode::control_loop, this));
  RCLCPP_INFO(get_logger(), "invdyn node ready. dof=%zu dt=%.6f", dof, dt_);
}

void InvDynNode::on_joint_state(const sensor_msgs::msg::JointState::SharedPtr msg){
  // 根据名称映射关节
  auto dof = core_.dof();
  for (size_t i=0; i<msg->name.size(); ++i){
    int k = core_.name_to_index(msg->name[i]);
    if (k<0 || (size_t)k>=dof) continue;
    if (i < msg->position.size()) q_[k] = msg->position[i];
    if (i < msg->velocity.size()) dq_[k] = msg->velocity[i];
  }
  core_.set_state(q_, dq_);
}

static std::vector<Waypoint> to_waypoints(const trajectory_msgs::msg::JointTrajectory& traj,
                                          const std::vector<std::string>& chain_names){
  std::vector<Waypoint> wps;
  std::vector<int> map_idx(chain_names.size(), -1);
  for (size_t j=0;j<chain_names.size();++j){
    for (size_t i=0;i<traj.joint_names.size();++i){
      if (traj.joint_names[i]==chain_names[j]){ map_idx[j]=i; break; }
    }
  }
  for (const auto& p : traj.points){
    Waypoint w; w.q.resize(chain_names.size(), 0.0);
    w.dq.resize(chain_names.size(), 0.0);
    w.ddq.resize(chain_names.size(), 0.0);
    for (size_t j=0;j<chain_names.size();++j){
      int i = map_idx[j]; if (i<0) continue;
      if (i < (int)p.positions.size())     w.q[j]  = p.positions[i];
      if (i < (int)p.velocities.size())    w.dq[j] = p.velocities[i];
      if (i < (int)p.accelerations.size()) w.ddq[j]= p.accelerations[i];
    }
    wps.push_back(w);
  }
  return wps;
}

void InvDynNode::on_trajectory(const trajectory_msgs::msg::JointTrajectory::SharedPtr msg){
  auto wps = to_waypoints(*msg, core_.joint_names());
  if (!wps.empty()){
    core_.set_waypoints(wps);
    RCLCPP_INFO(get_logger(), "Received JointTrajectory: points=%zu", wps.size());
  }
}

rclcpp_action::GoalResponse InvDynNode::on_goal(const rclcpp_action::GoalUUID &,
                                      std::shared_ptr<const FJT::Goal> goal){
  (void)goal;
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse InvDynNode::on_cancel(const std::shared_ptr<GoalHandleFJT>){
  core_.estop();
  return rclcpp_action::CancelResponse::ACCEPT;
}

void InvDynNode::on_accepted(const std::shared_ptr<GoalHandleFJT> goal_handle){
  auto goal = goal_handle->get_goal();
  trajectory_msgs::msg::JointTrajectory traj = goal->trajectory;
  auto wps = to_waypoints(traj, core_.joint_names());
  core_.set_waypoints(wps);
  std::thread([this, goal_handle](){
    rclcpp::Rate r(10);
    while (rclcpp::ok()){
      if (core_.goal_finished()){
        auto res = std::make_shared<FJT::Result>();
        goal_handle->succeed(res);
        return;
      }
      r.sleep();
    }
  }).detach();
}

void InvDynNode::control_loop(){
  auto tau = core_.step();
  std_msgs::msg::Float64MultiArray msg; msg.data = tau;
  pub_tau_->publish(msg);
}

} // 命名空间 invdynpd 结束

int main(int argc, char** argv){
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<invdynpd::InvDynNode>();
    rclcpp::spin(node);
  } catch (const std::exception& e){
    RCLCPP_ERROR(rclcpp::get_logger("invdyn_node"), "Exception: %s", e.what());
  }
  rclcpp::shutdown();
  return 0;
}
