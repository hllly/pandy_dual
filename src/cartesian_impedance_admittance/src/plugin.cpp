// 作者: hll（联系: 1757853547@qq.com）
// 功能: ROS2 控制器插件实现，整合笛卡尔阻抗/Admittance 核心
#include "cartesian_impedance_admittance/plugin.hpp"
#include <pluginlib/class_list_macros.hpp>

namespace cia {

controller_interface::CallbackReturn CartesianImpController::on_init(){
  try{
    auto nh = *get_node();
    nh->declare_parameter("robot_description", "");
    nh->declare_parameter("base_link", base_link_);
    nh->declare_parameter("tip_link", tip_link_);
    nh->declare_parameter("dt", dt_);
    nh->declare_parameter("torque_limit", tau_limit_);
  } catch(...) {
    return controller_interface::CallbackReturn::ERROR;
  }
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::InterfaceConfiguration CartesianImpController::command_interface_configuration() const{
  controller_interface::InterfaceConfiguration conf;
  conf.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  conf.names = {}; // 激活时按需声明
  return conf;
}
controller_interface::InterfaceConfiguration CartesianImpController::state_interface_configuration() const{
  controller_interface::InterfaceConfiguration conf;
  conf.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  conf.names = {}; // 接受全部状态接口，激活阶段再筛选
  return conf;
}

controller_interface::CallbackReturn CartesianImpController::on_configure(const rclcpp_lifecycle::State &){
  auto nh = get_node();
  std::string urdf_xml; nh->get_parameter("robot_description", urdf_xml);
  nh->get_parameter("base_link", base_link_);
  nh->get_parameter("tip_link", tip_link_);
  nh->get_parameter("dt", dt_);
  nh->get_parameter("torque_limit", tau_limit_);

  if (!core_.init_from_urdf(urdf_xml, base_link_, tip_link_, dt_)){
    RCLCPP_ERROR(nh->get_logger(), "Failed to init core from URDF");
    return controller_interface::CallbackReturn::ERROR;
  }
  size_t dof = core_.dof();

  auto get6 = [&](const std::string& ns, const cia::Six& def){
    cia::Six s=def;
    nh->declare_parameter(ns+".x", s.x); nh->declare_parameter(ns+".y", s.y); nh->declare_parameter(ns+".z", s.z);
    nh->declare_parameter(ns+".rx", s.rx); nh->declare_parameter(ns+".ry", s.ry); nh->declare_parameter(ns+".rz", s.rz);
    nh->get_parameter(ns+".x", s.x); nh->get_parameter(ns+".y", s.y); nh->get_parameter(ns+".z", s.z);
    nh->get_parameter(ns+".rx", s.rx); nh->get_parameter(ns+".ry", s.ry); nh->get_parameter(ns+".rz", s.rz);
    return s;
  };
  auto getv = [&](const std::string& name, double def){
    std::vector<double> v; nh->declare_parameter(name, std::vector<double>{}); nh->get_parameter(name, v);
    if (v.empty()) v = std::vector<double>(dof, def);
    if (v.size()==1 && dof>1) v = std::vector<double>(dof, v[0]);
    if (v.size()!=dof) v.resize(dof, v.back());
    return v;
  };

  imp_.stiffness = get6("impedance.stiffness", {1000,1000,1000, 50,50,50});
  imp_.damping   = get6("impedance.damping",   {60,60,60, 5,5,5});
  imp_.integral  = get6("impedance.integral",  {0,0,0, 0,0,0});
  nh->declare_parameter("impedance.enable_integral", imp_.enable_integral);
  nh->get_parameter("impedance.enable_integral", imp_.enable_integral);

  adm_.enable   = true; nh->declare_parameter("admittance.enable", adm_.enable); nh->get_parameter("admittance.enable", adm_.enable);
  adm_.mass     = get6("admittance.mass",     {3,3,3, 0.2,0.2,0.2});
  adm_.damping  = get6("admittance.damping",  {120,120,120, 4,4,4});
  adm_.stiffness= get6("admittance.stiffness",{0,0,0, 0,0,0});

  lims_.max_pos_err = get6("limits.max_pos_err", {0.05,0.05,0.05, 0.2,0.2,0.2});
  lims_.max_vel     = get6("limits.max_vel",     {0.5,0.5,0.5, 1.0,1.0,1.0});
  lims_.max_wrench  = get6("limits.max_wrench",  {50,50,50, 10,10,10});
  lims_.max_offset  = get6("limits.max_offset",  {0.1,0.1,0.1, 0.5,0.5,0.5});

  ns_.q_des = getv("nullspace.q_des", 0.0);
  nh->declare_parameter("nullspace.kp", ns_.kp); nh->declare_parameter("nullspace.kd", ns_.kd);
  nh->declare_parameter("nullspace.damping_lambda", ns_.damping_lambda);
  nh->get_parameter("nullspace.kp", ns_.kp); nh->get_parameter("nullspace.kd", ns_.kd);
  nh->get_parameter("nullspace.damping_lambda", ns_.damping_lambda);

  core_.set_impedance(imp_);
  core_.set_admittance(adm_);
  core_.set_nullspace(ns_);
  core_.set_limits(lims_);
  core_.set_torque_limit(tau_limit_);

  // 外部力矩订阅
  sub_wrench_ = nh->create_subscription<geometry_msgs::msg::WrenchStamped>("~/external_wrench", 50,
    std::bind(&CartesianImpController::on_wrench, this, std::placeholders::_1));

  // 服务接口
  srv_estop_ = nh->create_service<std_srvs::srv::Trigger>("~estop",
    [this](auto, auto res){ core_.estop(true); res->success=true; res->message="estop"; });
  srv_hold_ = nh->create_service<std_srvs::srv::Trigger>("~hold_current",
    [this](auto, auto res){ core_.hold_current_as_target(); res->success=true; res->message="hold current"; });

  RCLCPP_INFO(nh->get_logger(), "Configured. dof=%zu", dof);
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn CartesianImpController::on_activate(const rclcpp_lifecycle::State &){
  // 绑定硬件状态与命令接口
  const auto names = core_.joint_names();
  pos_if_.clear(); vel_if_.clear(); eff_if_.clear();
  for (const auto& s : state_interfaces_){
    if (std::find(names.begin(), names.end(), s.get_name())==names.end()) continue;
    if (s.get_interface_name()=="position") pos_if_.push_back(hardware_interface::LoanedStateInterface(s));
    if (s.get_interface_name()=="velocity") vel_if_.push_back(hardware_interface::LoanedStateInterface(s));
  }
  for (const auto& c : command_interfaces_){
    if (std::find(names.begin(), names.end(), c.get_name())==names.end()) continue;
    if (c.get_interface_name()=="effort") eff_if_.push_back(hardware_interface::LoanedCommandInterface(c));
  }
  if (pos_if_.size()!=names.size() || vel_if_.size()!=names.size() || eff_if_.size()!=names.size()){
    RCLCPP_ERROR(get_node()->get_logger(), "Interface mismatch pos=%zu vel=%zu eff=%zu dof=%zu",
      pos_if_.size(), vel_if_.size(), eff_if_.size(), names.size());
    return controller_interface::CallbackReturn::ERROR;
  }
  // 初始化目标为当前末端位姿
  std::vector<double> q(names.size(),0.0), dq(names.size(),0.0);
  for (size_t i=0;i<names.size();++i){ q[i]=pos_if_[i].get_value(); dq[i]=vel_if_[i].get_value(); }
  core_.set_state(q,dq);
  core_.hold_current_as_target();
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn CartesianImpController::on_deactivate(const rclcpp_lifecycle::State &){
  pos_if_.clear(); vel_if_.clear(); eff_if_.clear();
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::return_type CartesianImpController::update(const rclcpp::Time&, const rclcpp::Duration&){
  const size_t n = pos_if_.size();
  std::vector<double> q(n,0.0), dq(n,0.0);
  for (size_t i=0;i<n;++i){ q[i]=pos_if_[i].get_value(); dq[i]=vel_if_[i].get_value(); }
  core_.set_state(q,dq);
  auto tau = core_.step();
  if (tau.size()==n){
    for (size_t i=0;i<n;++i) eff_if_[i].set_value(tau[i]);
  }
  return controller_interface::return_type::OK;
}

void CartesianImpController::on_wrench(const geometry_msgs::msg::WrenchStamped::SharedPtr msg){
  cia::Six w;
  w.x = msg->wrench.force.x; w.y = msg->wrench.force.y; w.z = msg->wrench.force.z;
  w.rx= msg->wrench.torque.x; w.ry= msg->wrench.torque.y; w.rz= msg->wrench.torque.z;
  core_.set_external_wrench(w);
}

} // 命名空间 cia 结束

PLUGINLIB_EXPORT_CLASS(cia::CartesianImpController, controller_interface::ControllerInterface)
