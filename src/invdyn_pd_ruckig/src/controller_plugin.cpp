// 作者: hll（联系: 1757853547@qq.com）
// 功能: 逆动力学 PD Ruckig 控制 ROS2 插件实现
#include "invdyn_pd_ruckig/controller_plugin.hpp"
#include <pluginlib/class_list_macros.hpp>
#include <std_srvs/srv/trigger.hpp>

namespace invdynpd {

controller_interface::CallbackReturn InvDynController::on_init(){
  try {
    auto& nh = *get_node();
    nh->declare_parameter("robot_description", "");
    nh->declare_parameter("base_link", base_link_);
    nh->declare_parameter("tip_link", tip_link_);
    nh->declare_parameter("dt", dt_);
  } catch (...) {
    return controller_interface::CallbackReturn::ERROR;
  }
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::InterfaceConfiguration InvDynController::command_interface_configuration() const {
  controller_interface::InterfaceConfiguration conf;
  conf.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  conf.names.clear();
  // 命令接口在 on_configure 中按状态接口关节填充
  // 此处保持为空，控制管理器会在 on_activate 根据声明的接口进行分配
  return conf;
}

controller_interface::InterfaceConfiguration InvDynController::state_interface_configuration() const {
  controller_interface::InterfaceConfiguration conf;
  conf.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  conf.names.clear();
  // 期望所有关节提供位置和速度，实际关节名运行时获取
  // 控制管理器会传入全部状态接口，后续按链路名称筛选
  return conf;
}

controller_interface::CallbackReturn InvDynController::on_configure(const rclcpp_lifecycle::State &){
  auto nh = get_node();
  std::string urdf_xml; nh->get_parameter("robot_description", urdf_xml);
  nh->get_parameter("base_link", base_link_);
  nh->get_parameter("tip_link", tip_link_);
  nh->get_parameter("dt", dt_);

  if (!core_.init_from_urdf(urdf_xml, base_link_, tip_link_, dt_)){
    RCLCPP_ERROR(nh->get_logger(), "init_from_urdf failed");
    return controller_interface::CallbackReturn::ERROR;
  }
  size_t dof = core_.dof();
  auto getv = [&](const std::string& name, double def){
    std::vector<double> v; nh->declare_parameter(name, std::vector<double>{}); nh->get_parameter(name, v);
    if (v.empty()) v = std::vector<double>(dof, def);
    if (v.size()==1 && dof>1) v = std::vector<double>(dof, v[0]);
    if (v.size()!=dof) v.resize(dof, v.back());
    return v;
  };
  kp_ = getv("kp", 50.0);
  kd_ = getv("kd", 2.0);
  limits_.vmax = getv("max_velocity", 1.5);
  limits_.amax = getv("max_acceleration", 5.0);
  limits_.jmax = getv("max_jerk", 50.0);
  torque_limit_ = getv("torque_limit", 100.0);

  core_.set_pid(kp_, kd_);
  core_.set_limits(limits_);
  core_.set_torque_limit(torque_limit_);

  // 创建 FollowJointTrajectory 动作服务端
  act_fjt_ = rclcpp_action::create_server<FJT>(
    nh, "~/follow_joint_trajectory",
    std::bind(&InvDynController::on_goal, this, std::placeholders::_1, std::placeholders::_2),
    std::bind(&InvDynController::on_cancel, this, std::placeholders::_1),
    std::bind(&InvDynController::on_accepted, this, std::placeholders::_1)
  );
  // 急停与恢复服务
  srv_estop_ = nh->create_service<std_srvs::srv::Trigger>("~estop",
    [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
           std::shared_ptr<std_srvs::srv::Trigger::Response> res){ core_.estop(); res->success=true; res->message="e-stop"; });
  srv_resume_ = nh->create_service<std_srvs::srv::Trigger>("~resume",
    [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
           std::shared_ptr<std_srvs::srv::Trigger::Response> res){ core_.resume(); res->success=true; res->message="resume"; });

  RCLCPP_INFO(nh->get_logger(), "Configured. dof=%zu", dof);
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn InvDynController::on_activate(const rclcpp_lifecycle::State &){
  // 绑定状态与命令接口
  pos_if_.clear(); vel_if_.clear(); effort_if_.clear();
  const auto chain_names = core_.joint_names();
  // 获取状态接口
  for (const auto& s : state_interfaces_){
    auto ji = s.get_interface_name();
    auto jn = s.get_name();
    // 仅使用位置与速度接口
    if (ji=="position" && std::find(chain_names.begin(), chain_names.end(), jn)!=chain_names.end())
      pos_if_.push_back(hardware_interface::LoanedStateInterface(s));
    if (ji=="velocity" && std::find(chain_names.begin(), chain_names.end(), jn)!=chain_names.end())
      vel_if_.push_back(hardware_interface::LoanedStateInterface(s));
  }
  // 获取力矩命令接口
  for (const auto& c : command_interfaces_){
    if (c.get_interface_name()=="effort" &&
        std::find(chain_names.begin(), chain_names.end(), c.get_name())!=chain_names.end())
      effort_if_.push_back(hardware_interface::LoanedCommandInterface(c));
  }
  if (pos_if_.size()!=chain_names.size() || vel_if_.size()!=chain_names.size() || effort_if_.size()!=chain_names.size()){
    RCLCPP_ERROR(get_node()->get_logger(), "Interface count mismatch pos=%zu vel=%zu eff=%zu dof=%zu",
      pos_if_.size(), vel_if_.size(), effort_if_.size(), chain_names.size());
    return controller_interface::CallbackReturn::ERROR;
  }
  RCLCPP_INFO(get_node()->get_logger(), "Activated with %zu joints.", chain_names.size());
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn InvDynController::on_deactivate(const rclcpp_lifecycle::State &){
  pos_if_.clear(); vel_if_.clear(); effort_if_.clear();
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::return_type InvDynController::update(const rclcpp::Time&, const rclcpp::Duration&){
  // 读取当前状态
  const size_t n = pos_if_.size();
  std::vector<double> q(n,0.0), dq(n,0.0);
  for (size_t i=0;i<n;++i){
    q[i]  = pos_if_[i].get_value();
    dq[i] = vel_if_[i].get_value();
  }
  core_.set_state(q, dq);
  // 执行一步控制
  auto tau = core_.step();
  if (tau.size()==n){
    for (size_t i=0;i<n;++i) effort_if_[i].set_value(tau[i]);
  }
  return controller_interface::return_type::OK;
}

void InvDynController::accept_traj(const trajectory_msgs::msg::JointTrajectory& traj){
  // 按关节顺序映射到关键点
  const auto& chain_names = core_.joint_names();
  std::vector<int> map_idx(chain_names.size(), -1);
  for (size_t j=0;j<chain_names.size();++j){
    for (size_t i=0;i<traj.joint_names.size();++i){
      if (traj.joint_names[i]==chain_names[j]){ map_idx[j]=i; break; }
    }
  }
  std::vector<Waypoint> wps;
  for (const auto& p : traj.points){
    Waypoint w; w.q.resize(chain_names.size(),0.0);
    w.dq.resize(chain_names.size(),0.0);
    w.ddq.resize(chain_names.size(),0.0);
    for (size_t j=0;j<chain_names.size();++j){
      int i = map_idx[j]; if (i<0) continue;
      if (i<(int)p.positions.size())     w.q[j]=p.positions[i];
      if (i<(int)p.velocities.size())    w.dq[j]=p.velocities[i];
      if (i<(int)p.accelerations.size()) w.ddq[j]=p.accelerations[i];
    }
    wps.push_back(w);
  }
  core_.set_waypoints(wps);
}

rclcpp_action::GoalResponse InvDynController::on_goal(const rclcpp_action::GoalUUID &,
                                      std::shared_ptr<const FJT::Goal> goal){
  (void)goal; return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}
rclcpp_action::CancelResponse InvDynController::on_cancel(const std::shared_ptr<GoalHandleFJT>){
  core_.estop(); return rclcpp_action::CancelResponse::ACCEPT;
}
void InvDynController::on_accepted(const std::shared_ptr<GoalHandleFJT> gh){
  auto goal = gh->get_goal();
  accept_traj(goal->trajectory);
  std::thread([this, gh](){
    rclcpp::Rate rr(10);
    while (rclcpp::ok()){
      if (core_.goal_finished()){
        auto res = std::make_shared<FJT::Result>();
        gh->succeed(res); return;
      }
      rr.sleep();
    }
  }).detach();
}

} // 命名空间 invdynpd 结束

PLUGINLIB_EXPORT_CLASS(invdynpd::InvDynController, controller_interface::ControllerInterface)
