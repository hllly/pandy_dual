// 作者: hll（联系: 1757853547@qq.com）
// 功能: 笛卡尔阻抗/Admittance ROS 节点实现，负责参数加载与话题交互
#include "cartesian_impedance_admittance/node.hpp"
#include <urdf_parser/urdf_parser.h>

namespace cia {

std::vector<double> Node::get_vec(const std::string& name, size_t n, double def){
  std::vector<double> v;
  if (!this->has_parameter(name)) this->declare_parameter(name);
  v = this->get_parameter(name).as_double_array();
  if (v.empty()) v = std::vector<double>(n, def);
  if (v.size()==1 && n>1) v = std::vector<double>(n, v[0]);
  if (v.size()!=n) v.resize(n, v.back());
  return v;
}
cia::Six Node::get_six(const std::string& ns, const cia::Six& def){
  cia::Six s = def;
  auto set6=[&](const std::string& k, double& dst){
    if (!this->has_parameter(ns + "." + k)) this->declare_parameter(ns + "." + k, dst);
    this->get_parameter(ns + "." + k, dst);
  };
  set6("x", s.x); set6("y", s.y); set6("z", s.z);
  set6("rx", s.rx); set6("ry", s.ry); set6("rz", s.rz);
  return s;
}

Node::Node() : rclcpp::Node("cartesian_impedance_admittance_node"){
  // 读取控制所需参数
  this->declare_parameter("robot_description", std::string(""));
  this->declare_parameter("base_link", base_link_);
  this->declare_parameter("tip_link", tip_link_);
  this->declare_parameter("dt", dt_);
  this->declare_parameter("state_topic", state_topic_);
  this->declare_parameter("pose_topic", pose_topic_);
  this->declare_parameter("wrench_topic", wrench_topic_);
  this->declare_parameter("effort_topic", effort_topic_);

  this->get_parameter("base_link", base_link_);
  this->get_parameter("tip_link", tip_link_);
  this->get_parameter("dt", dt_);
  this->get_parameter("state_topic", state_topic_);
  this->get_parameter("pose_topic", pose_topic_);
  this->get_parameter("wrench_topic", wrench_topic_);
  this->get_parameter("effort_topic", effort_topic_);

  std::string urdf_xml; this->get_parameter("robot_description", urdf_xml);
  if (!core_.init_from_urdf(urdf_xml, base_link_, tip_link_, dt_)){
    throw std::runtime_error("Failed to init from URDF. Ensure robot_description is provided and includes inertias.");
  }
  auto dof = core_.dof();
  q_.assign(dof, 0.0); dq_.assign(dof, 0.0);

  // 配置阻抗参数
  cia::ImpedanceParams imp;
  imp.stiffness = get_six("impedance.stiffness", {1000,1000,1000, 50,50,50});
  imp.damping   = get_six("impedance.damping",   {60,60,60, 5,5,5});
  imp.integral  = get_six("impedance.integral",  {0,0,0, 0,0,0});
  this->declare_parameter("impedance.enable_integral", imp.enable_integral);
  this->get_parameter("impedance.enable_integral", imp.enable_integral);
  core_.set_impedance(imp);

  // 配置 Admittance 参数
  cia::AdmittanceParams adm;
  this->declare_parameter("admittance.enable", adm.enable);
  this->get_parameter("admittance.enable", adm.enable);
  adm.mass     = get_six("admittance.mass",     {3,3,3, 0.2,0.2,0.2});
  adm.damping  = get_six("admittance.damping",  {120,120,120, 4,4,4});
  adm.stiffness= get_six("admittance.stiffness",{0,0,0, 0,0,0});
  core_.set_admittance(adm);

  // 限制器设置
  cia::Limits6 lims;
  lims.max_pos_err = get_six("limits.max_pos_err", {0.05,0.05,0.05, 0.2,0.2,0.2});
  lims.max_vel     = get_six("limits.max_vel",     {0.5,0.5,0.5, 1.0,1.0,1.0});
  lims.max_wrench  = get_six("limits.max_wrench",  {50,50,50, 10,10,10});
  lims.max_offset  = get_six("limits.max_offset",  {0.1,0.1,0.1, 0.5,0.5,0.5});
  core_.set_limits(lims);

  // 零空间姿态控制参数
  cia::NullspaceParams ns;
  ns.q_des = get_vec("nullspace.q_des", dof, 0.0);
  this->declare_parameter("nullspace.kp", ns.kp);
  this->declare_parameter("nullspace.kd", ns.kd);
  this->declare_parameter("nullspace.damping_lambda", ns.damping_lambda);
  this->get_parameter("nullspace.kp", ns.kp);
  this->get_parameter("nullspace.kd", ns.kd);
  this->get_parameter("nullspace.damping_lambda", ns.damping_lambda);
  core_.set_nullspace(ns);

  // 力矩饱和限制
  double tau_lim=200.0; this->declare_parameter("torque_limit", tau_lim); this->get_parameter("torque_limit", tau_lim);
  core_.set_torque_limit(tau_lim);

  // 建立话题订阅/发布与服务
  pub_tau_ = this->create_publisher<std_msgs::msg::Float64MultiArray>(effort_topic_, 10);
  sub_js_  = this->create_subscription<sensor_msgs::msg::JointState>(state_topic_, 50, std::bind(&Node::on_js, this, std::placeholders::_1));
  sub_pose_= this->create_subscription<geometry_msgs::msg::PoseStamped>(pose_topic_, 10, std::bind(&Node::on_pose, this, std::placeholders::_1));
  sub_wrench_= this->create_subscription<geometry_msgs::msg::WrenchStamped>(wrench_topic_, 50, std::bind(&Node::on_wrench, this, std::placeholders::_1));

  srv_estop_ = this->create_service<std_srvs::srv::Trigger>("~estop",
      [this](auto, auto res){ core_.estop(true); res->success=true; res->message="estop on"; });
  srv_hold_  = this->create_service<std_srvs::srv::Trigger>("~hold_current",
      [this](auto, auto res){ core_.hold_current_as_target(); res->success=true; res->message="hold now pose as target"; });

  timer_ = this->create_wall_timer(std::chrono::duration<double>(dt_), std::bind(&Node::loop, this));
  RCLCPP_INFO(get_logger(), "Cartesian Impedance + Admittance node ready. dof=%zu dt=%.6f", dof, dt_);
}

void Node::on_js(const sensor_msgs::msg::JointState::SharedPtr msg){
  auto dof = core_.dof();
  for (size_t i=0;i<msg->name.size(); ++i){
    int k = core_.name_to_index(msg->name[i]);
    if (k<0 || (size_t)k>=dof) continue;
    if (i < msg->position.size()) q_[k] = msg->position[i];
    if (i < msg->velocity.size()) dq_[k] = msg->velocity[i];
  }
  core_.set_state(q_, dq_);
}
void Node::on_pose(const geometry_msgs::msg::PoseStamped::SharedPtr msg){
  (void)msg->header; // 默认使用 base_link 坐标系
  const auto& p = msg->pose.position;
  const auto& o = msg->pose.orientation;
  KDL::Frame f(KDL::Rotation::Quaternion(o.x,o.y,o.z,o.w), KDL::Vector(p.x,p.y,p.z));
  core_.set_target_pose(f);
}
void Node::on_wrench(const geometry_msgs::msg::WrenchStamped::SharedPtr msg){
  cia::Six w;
  w.x = msg->wrench.force.x; w.y = msg->wrench.force.y; w.z = msg->wrench.force.z;
  w.rx= msg->wrench.torque.x; w.ry= msg->wrench.torque.y; w.rz= msg->wrench.torque.z;
  core_.set_external_wrench(w);
}

void Node::loop(){
  auto tau = core_.step();
  std_msgs::msg::Float64MultiArray out; out.data = tau;
  pub_tau_->publish(out);
}

} // 命名空间 cia 结束

// 程序入口：初始化节点并运行
int main(int argc, char** argv){
  rclcpp::init(argc, argv);
  try {
    auto n = std::make_shared<cia::Node>();
    rclcpp::spin(n);
  } catch (const std::exception& e){
    RCLCPP_ERROR(rclcpp::get_logger("cia_node"), "Exception: %s", e.what());
  }
  rclcpp::shutdown();
  return 0;
}
