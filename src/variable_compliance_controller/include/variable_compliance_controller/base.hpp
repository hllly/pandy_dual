// 作者: pj（联系: 1757853547@qq.com）
// 功能: 可变阻抗/compliance 控制器基础实现
#pragma once
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/wrench_stamped.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_srvs/srv/trigger.hpp>

#include <kdl/tree.hpp>
#include <kdl/chain.hpp>
#include <kdl/chaindynparam.hpp>
#include <kdl/chainjnttojacsolver.hpp>
#include <kdl/chainfksolverpos_recursive.hpp>
#include <kdl_parser/kdl_parser.hpp>
#include <urdf_parser/urdf_parser.h>

#include <Eigen/Dense>
#include <optional>
#include <algorithm>

namespace cc {

struct Params {
  double dt{0.005};
  std::vector<double> viscous;      // 粘性阻尼系数（Nm·s/rad）
  std::vector<double> torque_limit; // 力矩限制（Nm）
  bool gravity_comp{true};
};

inline Eigen::Matrix3d quatToR(double w,double x,double y,double z){
  Eigen::Quaterniond q(w,x,y,z);
  return q.normalized().toRotationMatrix();
}

inline Eigen::Vector3d logMap(const Eigen::Matrix3d& R){
  Eigen::AngleAxisd aa(R);
  return aa.axis() * aa.angle();
}

class Dyn {
public:
  bool init_from_urdf(const std::string& urdf_xml, const std::string& base, const std::string& tip){
    if (urdf_xml.empty()) return false;
    if (!kdl_parser::treeFromString(urdf_xml, tree_)) return false;
    if (!tree_.getChain(base, tip, chain_)) return false;
    dof_ = chain_.getNrOfJoints();
    grav_ = KDL::Vector(0,0,-9.81);
    dyn_ = std::make_unique<KDL::ChainDynParam>(chain_, grav_);
    fk_  = std::make_unique<KDL::ChainFkSolverPos_recursive>(chain_);
    jac_ = std::make_unique<KDL::ChainJntToJacSolver>(chain_);
    joint_names_.clear();
    for (unsigned int i=0;i<chain_.getNrOfSegments(); ++i){
      const auto& j = chain_.getSegment(i).getJoint();
      if (j.getType()!=KDL::Joint::None) joint_names_.push_back(j.getName());
    }
    return true;
  }
  size_t dof() const { return dof_; }
  const std::vector<std::string>& joint_names() const { return joint_names_; }

  void compute_dyn(const std::vector<double>& q, const std::vector<double>& dq, Eigen::MatrixXd& M, Eigen::VectorXd& C, Eigen::VectorXd& G){
    if (!dyn_){
      size_t n = q.size();
      M = Eigen::MatrixXd::Identity(n,n);
      C = Eigen::VectorXd::Zero(n);
      G = Eigen::VectorXd::Zero(n);
      return;
    }
    const size_t n = dof_;
    KDL::JntArray qk(n), dqk(n);
    for (size_t i=0;i<n;++i){ qk(i) = (i<q.size()? q[i]:0.0); dqk(i)=(i<dq.size()? dq[i]:0.0); }
    KDL::JntSpaceInertiaMatrix Mk(n); KDL::JntArray Ck(n), Gk(n);
    dyn_->JntToMass(qk, Mk);
    dyn_->JntToCoriolis(qk, dqk, Ck);
    dyn_->JntToGravity(qk, Gk);
    M = Eigen::MatrixXd::Zero(n,n);
    for (size_t r=0;r<n; ++r) for (size_t c=0;c<n; ++c) M(r,c) = Mk(r,c);
    C = Eigen::VectorXd(n); for (size_t i=0;i<n;++i) C(i) = Ck(i);
    G = Eigen::VectorXd(n); for (size_t i=0;i<n;++i) G(i) = Gk(i);
  }

  void compute_fk_jac(const std::vector<double>& q, Eigen::Isometry3d& T, Eigen::MatrixXd& J){
    const size_t n = dof_>0? dof_ : q.size();
    if (!fk_ || !jac_){
      // 回退策略：使用单位姿态与零雅可比
      T.setIdentity();
      J = Eigen::MatrixXd::Zero(6, n);
      J.bottomRows(n) = Eigen::MatrixXd::Identity(n,n).topRows(6);
      return;
    }
    KDL::JntArray qk(n);
    for (size_t i=0;i<n;++i) qk(i) = (i<q.size()? q[i]:0.0);
    KDL::Frame fk;
    fk_->JntToCart(qk, fk);
    T.setIdentity();
    T.translation() = Eigen::Vector3d(fk.p.x(), fk.p.y(), fk.p.z());
    double x,y,z,w; fk.M.GetQuaternion(x,y,z,w);
    T.linear() = quatToR(w,x,y,z);

    KDL::Jacobian Jk(n);
    jac_->JntToJac(qk, Jk);
    J = Eigen::MatrixXd::Zero(6,n);
    for (size_t r=0;r<6; ++r) for (size_t c=0;c<n; ++c) J(r,c) = Jk(r,c);
  }

private:
  KDL::Tree tree_; KDL::Chain chain_;
  KDL::Vector grav_;
  size_t dof_{0};
  std::vector<std::string> joint_names_;
  std::unique_ptr<KDL::ChainDynParam> dyn_;
  std::unique_ptr<KDL::ChainFkSolverPos_recursive> fk_;
  std::unique_ptr<KDL::ChainJntToJacSolver> jac_;
};

struct Targets {
  // 笛卡尔目标位姿/速度以及期望力
  Eigen::Vector3d p_d{0,0,0.5};
  Eigen::Matrix3d R_d{Eigen::Matrix3d::Identity()};
  Eigen::Vector3d xd_d{Eigen::Vector3d::Zero()};
  Eigen::Vector3d wd_d{Eigen::Vector3d::Zero()};
  Eigen::Vector3d F_d{Eigen::Vector3d::Zero()};
  Eigen::Vector3d M_d{Eigen::Vector3d::Zero()};
  bool have_pose{false}, have_force{false};
};

class BaseNode : public rclcpp::Node {
public:
  BaseNode(const std::string& name) : rclcpp::Node(name) {}

protected:
  Params P;
  std::string base_link{"base_link"}, tip_link{"tool0"};
  std::string state_topic{"/joint_states"}, ft_topic{"/ft_sensor"};
  std::string torque_topic{"torque_cmd"};

  Dyn dyn;
  std::vector<std::string> order;
  std::vector<double> q, dq;
  Targets tgt;
  bool have_state{false}, estop{false};

  // 通信句柄
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub_js;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr sub_pose;
  rclcpp::Subscription<geometry_msgs::msg::WrenchStamped>::SharedPtr sub_ft;
  rclcpp::Subscription<geometry_msgs::msg::WrenchStamped>::SharedPtr sub_target_wrench;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr pub_tau;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_estop, srv_hold;
  rclcpp::TimerBase::SharedPtr timer;

  // 最新的末端测量力（假设在工具坐标系）
  Eigen::Vector3d Fm{Eigen::Vector3d::Zero()}, Mm{Eigen::Vector3d::Zero()};

  void init_common(const std::string& banner){
    this->declare_parameter("robot_description", std::string(""));
    this->declare_parameter("base_link", base_link);
    this->declare_parameter("tip_link", tip_link);
    this->declare_parameter("state_topic", state_topic);
    this->declare_parameter("ft_topic", ft_topic);
    this->declare_parameter("torque_topic", torque_topic);
    this->declare_parameter("dt", P.dt);
    this->declare_parameter("gravity_comp", P.gravity_comp);
    this->get_parameter("base_link", base_link);
    this->get_parameter("tip_link", tip_link);
    this->get_parameter("state_topic", state_topic);
    this->get_parameter("ft_topic", ft_topic);
    this->get_parameter("torque_topic", torque_topic);
    this->get_parameter("dt", P.dt);
    this->get_parameter("gravity_comp", P.gravity_comp);

    std::string urdf_xml; this->get_parameter("robot_description", urdf_xml);
    if (!dyn.init_from_urdf(urdf_xml, base_link, tip_link)){
      RCLCPP_WARN(get_logger(), "KDL init failed; using identity models. Provide URDF for proper FK/Jac/Dynamics.");
    }
    size_t n = dyn.dof()>0? dyn.dof(): 6;
    order = dyn.joint_names();
    if (order.empty()){ order = std::vector<std::string>(n); for (size_t i=0;i<n; ++i) order[i]="joint"+std::to_string(i+1); }

    auto pad=[&](std::vector<double>& v, double d){ if (v.empty()) v.resize(n, d); if (v.size()==1) v=std::vector<double>(n, v[0]); if (v.size()!=n) v.resize(n, v.back()); };
    P.viscous = this->declare_parameter("viscous", std::vector<double>{0.0});
    P.torque_limit = this->declare_parameter("torque_limit", std::vector<double>{50.0});
    pad(P.viscous, 0.0); pad(P.torque_limit, 50.0);

    q.assign(n,0.0); dq.assign(n,0.0);

    // 初始化订阅与发布
    pub_tau = this->create_publisher<std_msgs::msg::Float64MultiArray>(torque_topic, 10);
    sub_js = this->create_subscription<sensor_msgs::msg::JointState>(state_topic, 50, std::bind(&BaseNode::on_js, this, std::placeholders::_1));
    sub_pose = this->create_subscription<geometry_msgs::msg::PoseStamped>("~target_pose", 10, std::bind(&BaseNode::on_pose, this, std::placeholders::_1));
    sub_ft   = this->create_subscription<geometry_msgs::msg::WrenchStamped>(ft_topic, 10, std::bind(&BaseNode::on_ft, this, std::placeholders::_1));
    sub_target_wrench = this->create_subscription<geometry_msgs::msg::WrenchStamped>("~target_wrench", 10, std::bind(&BaseNode::on_target_wrench, this, std::placeholders::_1));
    srv_estop = this->create_service<std_srvs::srv::Trigger>("~estop", [this](auto, auto res){ estop=true; res->success=true; res->message="estop"; });
    srv_hold  = this->create_service<std_srvs::srv::Trigger>("~hold_current", [this](auto, auto res){ hold_current(); res->success=true; res->message="holding"; });

    timer = this->create_wall_timer(std::chrono::duration<double>(P.dt), std::bind(&BaseNode::loop, this));
    RCLCPP_INFO(get_logger(), "%s ready. dof=%zu dt=%.3f", banner.c_str(), order.size(), P.dt);
  }

  void hold_current(){
    // 将当前末端姿态（FK）设置为新的目标
    Eigen::Isometry3d T; Eigen::MatrixXd J;
    dyn.compute_fk_jac(q, T, J);
    tgt.p_d = T.translation();
    tgt.R_d = T.linear();
    tgt.xd_d.setZero(); tgt.wd_d.setZero();
    tgt.have_pose = true;
  }

  void on_js(const sensor_msgs::msg::JointState::SharedPtr msg){
    for (size_t i=0;i<msg->name.size(); ++i){
      auto it = std::find(order.begin(), order.end(), msg->name[i]);
      if (it==order.end()) continue;
      size_t k = std::distance(order.begin(), it);
      if (i<msg->position.size()) q[k] = msg->position[i];
      if (i<msg->velocity.size()) dq[k] = msg->velocity[i];
    }
    have_state = true;
  }

  void on_pose(const geometry_msgs::msg::PoseStamped::SharedPtr msg){
    tgt.p_d = Eigen::Vector3d(msg->pose.position.x, msg->pose.position.y, msg->pose.position.z);
    tgt.R_d = quatToR(msg->pose.orientation.w, msg->pose.orientation.x, msg->pose.orientation.y, msg->pose.orientation.z);
    tgt.have_pose = true;
  }

  void on_ft(const geometry_msgs::msg::WrenchStamped::SharedPtr msg){
    Fm = Eigen::Vector3d(msg->wrench.force.x, msg->wrench.force.y, msg->wrench.force.z);
    Mm = Eigen::Vector3d(msg->wrench.torque.x, msg->wrench.torque.y, msg->wrench.torque.z);
  }
  void on_target_wrench(const geometry_msgs::msg::WrenchStamped::SharedPtr msg){
    tgt.F_d = Eigen::Vector3d(msg->wrench.force.x, msg->wrench.force.y, msg->wrench.force.z);
    tgt.M_d = Eigen::Vector3d(msg->wrench.torque.x, msg->wrench.torque.y, msg->wrench.torque.z);
    tgt.have_force = true;
  }

  void loop(){
    if (!have_state) return;
    std::vector<double> tau = estop ? std::vector<double>(q.size(),0.0) : compute_tau();
    for (size_t i=0;i<tau.size(); ++i){
      double lim = P.torque_limit[i];
      if (tau[i]> lim) tau[i]=lim;
      if (tau[i]<-lim) tau[i]=-lim;
    }
    std_msgs::msg::Float64MultiArray m; m.data = tau; pub_tau->publish(m);
  }

  virtual std::vector<double> compute_tau() = 0;

  Eigen::VectorXd EV(const std::vector<double>& v) const { return Eigen::Map<const Eigen::VectorXd>(v.data(), v.size()); }
  std::vector<double> SV(const Eigen::VectorXd& v) const { return std::vector<double>(v.data(), v.data()+v.size()); }
};

} // 命名空间 cc 结束


namespace cc {

class VariableComplianceNode : public BaseNode {
public:
  VariableComplianceNode() : BaseNode("variable_compliance_controller"){
    // 各轴的增益上下限（六维）
    Kmin = declare_parameter("Kmin", std::vector<double>{100,100,100, 8,8,8});
    Kmax = declare_parameter("Kmax", std::vector<double>{600,600,600, 25,25,25});
    Dmin = declare_parameter("Dmin", std::vector<double>{20,20,20, 1.5,1.5,1.5});
    Dmax = declare_parameter("Dmax", std::vector<double>{80,80,80, 4,4,4});
    // 调度阈值参数
    e_low  = declare_parameter("e_low", 0.005);   // [m] or [rad] equiv for rot
    e_high = declare_parameter("e_high", 0.05);
    F_thr  = declare_parameter("F_thr", 10.0);    // [N]
    init_common("Variable Stiffness/Damping (VSA/VDC)");
    auto pad6=[&](std::vector<double>& v,double d){ if(v.size()==1) v=std::vector<double>(6,v[0]); if(v.size()!=6) v.resize(6, d); };
    pad6(Kmin,100); pad6(Kmax,600); pad6(Dmin,20); pad6(Dmax,80);
  }

  std::vector<double> compute_tau() override {
    // 计算前向运动学与雅可比
    Eigen::Isometry3d T; Eigen::MatrixXd J;
    dyn.compute_fk_jac(q, T, J);
    Eigen::VectorXd twist = J * EV(dq);
    Eigen::Vector3d p = T.translation();
    Eigen::Matrix3d R = T.linear();
    Eigen::Vector3d epos = (tgt.have_pose? tgt.p_d : p) - p;
    Eigen::Vector3d erot = logMap(R.transpose() * (tgt.have_pose? tgt.R_d : R));
    Eigen::VectorXd e6(6); e6 << epos, erot;

    // 根据误差和测得力大小对每个方向调节增益
    Eigen::VectorXd Wcmd(6); Wcmd.setZero();
    Eigen::VectorXd xd = twist;

    Eigen::VectorXd Fmeas(6); Fmeas << Fm, Mm;

    for (int i=0;i<6; ++i){
      double eabs = std::fabs(e6(i));
      // 位置调度：远离目标时增刚，接近时减小刚度
      double se = 0.0;
      if (eabs <= e_low) se = 0.0;
      else if (eabs >= e_high) se = 1.0;
      else se = (eabs - e_low) / std::max(1e-9, (e_high - e_low));
      // 接触力过大时进一步软化
      double sf = 0.0;
      if (std::fabs(Fmeas(i)) > F_thr) sf = 0.0; // 完全软化
      else sf = 1.0;
      double s = std::clamp(0.7*se + 0.3*sf, 0.0, 1.0);
      double Ki = Kmin[i] + s*(Kmax[i]-Kmin[i]);
      double Di = Dmin[i] + s*(Dmax[i]-Dmin[i]);
      Wcmd(i) = Ki*e6(i) - Di*xd(i);
    }

    // 计算输出力矩
    Eigen::MatrixXd M; Eigen::VectorXd C, G;
    dyn.compute_dyn(q, dq, M, C, G);
    Eigen::VectorXd tau = J.transpose()*Wcmd;
    if (P.gravity_comp) tau += G;
    tau += EV(P.viscous).cwiseProduct(EV(dq));
    return SV(tau);
  }

private:
    std::vector<double> Kmin, Kmax, Dmin, Dmax;
    double e_low{0.005}, e_high{0.05}, F_thr{10.0};
};

class ControllerNode : public VariableComplianceNode {
public: ControllerNode() : VariableComplianceNode() {}
};

} // 命名空间 cc 结束
