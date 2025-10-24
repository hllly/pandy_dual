// 作者: hll（联系: 1757853547@qq.com）
// 功能: ROS2 节点实现，完成参数装载、话题交互与控制循环
#include "nmpc_cbf_controller/node.hpp"
#include <urdf_parser/urdf_parser.h>
#include <algorithm>

namespace nmpc {

std::vector<double> Node::param_vec(const std::string& name, size_t n, double def){
  // 读取参数向量，若长度不足则自动填充默认值
  std::vector<double> v;
  if (!this->has_parameter(name)) this->declare_parameter(name);
  v = this->get_parameter(name).as_double_array();
  if (v.empty()) v = std::vector<double>(n, def);
  if (v.size()==1 && n>1) v = std::vector<double>(n, v[0]);
  if (v.size()!=n) v.resize(n, v.back());
  return v;
}

Node::Node() : rclcpp::Node("nmpc_cbf_node"){
  // 声明基本参数
  this->declare_parameter("robot_description", std::string(""));
  this->declare_parameter("base_link", base_link_);
  this->declare_parameter("tip_link", tip_link_);
  this->declare_parameter("dt", dt_);
  this->declare_parameter("state_topic", state_topic_);
  this->declare_parameter("vel_topic", vel_topic_);
  this->declare_parameter("traj_topic", traj_topic_);

  // 读取参数到成员变量
  this->get_parameter("base_link", base_link_);
  this->get_parameter("tip_link", tip_link_);
  this->get_parameter("dt", dt_);
  this->get_parameter("state_topic", state_topic_);
  this->get_parameter("vel_topic", vel_topic_);
  this->get_parameter("traj_topic", traj_topic_);

  // 读取 NMPC/CBF 相关参数
  this->declare_parameter("horizon_N", 20);
  this->declare_parameter("cbf_alpha", 5.0);
  this->declare_parameter("enable_cbf", true);
  cfg_.horizon_N = this->get_parameter("horizon_N").as_int();
  cfg_.dt = dt_;
  cfg_.cbf_alpha = this->get_parameter("cbf_alpha").as_double();
  cfg_.enable_cbf = this->get_parameter("enable_cbf").as_bool();

  std::string urdf_xml; this->get_parameter("robot_description", urdf_xml);

  // 临时构建 KDL 模型以获取自由度数量
  nmpc::KDLModel tmp;
  if (!tmp.init_from_urdf(urdf_xml, base_link_, tip_link_)){
    throw std::runtime_error("Failed to init KDL from URDF. Ensure robot_description includes inertias and correct links.");
  }
  size_t n = tmp.dof();
  cfg_.w.q  = param_vec("weights.q",  n, 1.0);
  cfg_.w.qf = param_vec("weights.qf", n, 10.0);
  cfg_.w.r  = param_vec("weights.r",  n, 0.1);
  cfg_.lim.q_min = param_vec("limits.q_min", n, -3.14);
  cfg_.lim.q_max = param_vec("limits.q_max", n,  3.14);
  cfg_.lim.u_min = param_vec("limits.u_min", n, -1.0);
  cfg_.lim.u_max = param_vec("limits.u_max", n,  1.0);

  if (!ctl_.init_from_urdf(urdf_xml, base_link_, tip_link_, cfg_)){
    throw std::runtime_error("Controller init failed.");
  }

  q_.assign(n, 0.0); dq_.assign(n, 0.0);
  order_ = ctl_.joint_names();

  // 建立话题/服务通信
  pub_qdot_ = this->create_publisher<std_msgs::msg::Float64MultiArray>("/nmpc_cbf/qdot_cmd", 10);
  sub_js_ = this->create_subscription<sensor_msgs::msg::JointState>(state_topic_, 50, std::bind(&Node::on_js, this, std::placeholders::_1));
  sub_pose_ = this->create_subscription<geometry_msgs::msg::PoseStamped>("~pose_target", 10, std::bind(&Node::on_pose, this, std::placeholders::_1));
  sub_traj_ = this->create_subscription<trajectory_msgs::msg::JointTrajectory>(traj_topic_, 10, std::bind(&Node::on_traj, this, std::placeholders::_1));

  srv_enable_cbf_ = this->create_service<std_srvs::srv::Trigger>("~enable_cbf",
    [this](auto, auto res){ cfg_.enable_cbf = true; res->success=true; res->message="cbf enabled"; });
  srv_disable_cbf_ = this->create_service<std_srvs::srv::Trigger>("~disable_cbf",
    [this](auto, auto res){ cfg_.enable_cbf = false; res->success=true; res->message="cbf disabled"; });

  timer_ = this->create_wall_timer(std::chrono::duration<double>(dt_), std::bind(&Node::loop, this));
  RCLCPP_INFO(get_logger(), "nmpc_cbf node ready. dof=%zu dt=%.3f", n, dt_);
}

void Node::on_js(const sensor_msgs::msg::JointState::SharedPtr msg){
  // 将传入的关节状态映射到控制器所需顺序
  const size_t n = order_.size();
  for (size_t i=0;i<msg->name.size(); ++i){
    auto it = std::find(order_.begin(), order_.end(), msg->name[i]);
    if (it==order_.end()) continue;
    size_t k = std::distance(order_.begin(), it);
    if (i<msg->position.size()) q_[k] = msg->position[i];
    if (i<msg->velocity.size()) dq_[k] = msg->velocity[i];
  }
}

void Node::on_pose(const geometry_msgs::msg::PoseStamped::SharedPtr msg){
  // 设置期望姿态：位置向量与角轴表示
  (void)msg->header;
  Eigen::Vector3d p(msg->pose.position.x, msg->pose.position.y, msg->pose.position.z);
  // 将四元数转为角轴向量
  Eigen::Quaterniond q(msg->pose.orientation.w, msg->pose.orientation.x, msg->pose.orientation.y, msg->pose.orientation.z);
  Eigen::AngleAxisd aa(q);
  Eigen::Vector3d w = aa.axis() * aa.angle();
  ctl_.set_target_pose(p, w);
}

void Node::on_traj(const trajectory_msgs::msg::JointTrajectory::SharedPtr msg){
  // 取轨迹最后一点作为目标关节配置
  if (msg->points.empty()) return;
  auto last = msg->points.back();
  std::vector<double> qd(order_.size(), 0.0);
  for (size_t i=0;i<msg->joint_names.size(); ++i){
    auto it = std::find(order_.begin(), order_.end(), msg->joint_names[i]);
    if (it==order_.end()) continue;
    size_t k = std::distance(order_.begin(), it);
    if (i<last.positions.size()) qd[k] = last.positions[i];
  }
  ctl_.set_target_joints(qd);
}

void Node::loop(){
  // 周期性计算控制输入并发布
  auto u = ctl_.step(q_, dq_);
  std_msgs::msg::Float64MultiArray out; out.data = u;
  pub_qdot_->publish(out);
}

} // 命名空间 nmpc 结束

int main(int argc, char** argv){
  rclcpp::init(argc, argv);
  try{
    auto n = std::make_shared<nmpc::Node>();
    rclcpp::spin(n);
  }catch(const std::exception& e){
    RCLCPP_ERROR(rclcpp::get_logger("nmpc_cbf"), "Exception: %s", e.what());
  }
  rclcpp::shutdown();
  return 0;
}
