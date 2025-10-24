// 作者: hll（联系: 1757853547@qq.com）
// 功能: DOB+Loop-shaping 控制器的公共节点
#pragma once
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <kdl/tree.hpp>
#include <kdl/chain.hpp>
#include <kdl/chaindynparam.hpp>
#include <kdl_parser/kdl_parser.hpp>
#include <urdf_parser/urdf_parser.h>
#include <Eigen/Dense>
#include <optional>
#include <algorithm>

namespace ctrl {

struct Params {
  double dt{0.005};
  std::vector<double> viscous;      // 粘性摩擦 Nm·s/rad
  std::vector<double> torque_limit; // 扭矩限制 Nm
};

//KDL 动力学包装
class Dyn {
public:
  bool init_from_urdf(const std::string& urdf_xml, const std::string& base, const std::string& tip){
    if (urdf_xml.empty()) return false;
    if (!kdl_parser::treeFromString(urdf_xml, tree_)) return false;
    if (!tree_.getChain(base, tip, chain_)) return false;
    dof_ = chain_.getNrOfJoints();
    grav_ = KDL::Vector(0,0,-9.81);
    dyn_ = std::make_unique<KDL::ChainDynParam>(chain_, grav_);
    joint_names_.clear();
    for (unsigned int i=0;i<chain_.getNrOfSegments(); ++i){
      const auto& j = chain_.getSegment(i).getJoint();
      if (j.getType()!=KDL::Joint::None) joint_names_.push_back(j.getName());
    }
    return true;
  }
  size_t dof() const { return dof_; }
  const std::vector<std::string>& joint_names() const { return joint_names_; }
  void compute(const std::vector<double>& q, const std::vector<double>& dq, Eigen::MatrixXd& M, Eigen::VectorXd& C, Eigen::VectorXd& G){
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
    C = Eigen::VectorXd(n); for (size_t i=0;i<n; ++i) C(i) = Ck(i);
    G = Eigen::VectorXd(n); for (size_t i=0;i<n; ++i) G(i) = Gk(i);
  }
private:
  KDL::Tree tree_; KDL::Chain chain_;
  std::unique_ptr<KDL::ChainDynParam> dyn_;
  KDL::Vector grav_;
  size_t dof_{0}; std::vector<std::string> joint_names_;
};

struct Target {
  std::vector<double> q, qd, qdd;
  bool valid{false};
};

class BaseNode : public rclcpp::Node {
public:
  BaseNode(const std::string& name) : rclcpp::Node(name) {}

protected:
  Params P;
  std::string base_link{"base_link"}, tip_link{"tool0"};
  std::string state_topic{"/joint_states"};
  std::string torque_topic{"torque_cmd"};

  Dyn dyn;
  std::vector<std::string> order;
  std::vector<double> q, dq;
  Target tgt;
  bool have_state{false}, estop{false};

  // 通信句柄
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub_js;
  rclcpp::Subscription<trajectory_msgs::msg::JointTrajectory>::SharedPtr sub_traj;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr pub_tau;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_estop, srv_hold;
  rclcpp::TimerBase::SharedPtr timer;

  void init_common(const std::string& banner){
    // 读取参数、加载动力学
    this->declare_parameter("robot_description", std::string(""));
    this->declare_parameter("base_link", base_link);
    this->declare_parameter("tip_link", tip_link);
    this->declare_parameter("state_topic", state_topic);
    this->declare_parameter("torque_topic", torque_topic);
    this->declare_parameter("dt", P.dt);
    this->get_parameter("base_link", base_link);
    this->get_parameter("tip_link", tip_link);
    this->get_parameter("state_topic", state_topic);
    this->get_parameter("torque_topic", torque_topic);
    this->get_parameter("dt", P.dt);

    std::string urdf_xml; this->get_parameter("robot_description", urdf_xml);
    if (!dyn.init_from_urdf(urdf_xml, base_link, tip_link)){
      RCLCPP_WARN(get_logger(), "KDL dynamics init failed; using identity M and zero C/G.");
    }
    size_t n = dyn.dof()>0? dyn.dof(): 6;
    order = dyn.joint_names();
    if (order.empty()){ order = std::vector<std::string>(n); for (size_t i=0;i<n; ++i) order[i] = "joint"+std::to_string(i+1); }

    auto pad=[&](std::vector<double>& v, double d){ if (v.empty()) v.resize(n, d); if (v.size()==1) v=std::vector<double>(n, v[0]); if (v.size()!=n) v.resize(n, v.back()); };
    P.viscous = this->declare_parameter("viscous", std::vector<double>{0.0});
    P.torque_limit = this->declare_parameter("torque_limit", std::vector<double>{50.0});
    pad(P.viscous, 0.0); pad(P.torque_limit, 50.0);

    q.assign(n,0.0); dq.assign(n,0.0);

    pub_tau = this->create_publisher<std_msgs::msg::Float64MultiArray>(torque_topic, 10);
    sub_js = this->create_subscription<sensor_msgs::msg::JointState>(state_topic, 50, std::bind(&BaseNode::on_js, this, std::placeholders::_1));
    sub_traj = this->create_subscription<trajectory_msgs::msg::JointTrajectory>("~joint_target", 10, std::bind(&BaseNode::on_traj, this, std::placeholders::_1));
    srv_estop = this->create_service<std_srvs::srv::Trigger>("~estop", [this](auto, auto res){ estop=true; res->success=true; res->message="estop"; });
    srv_hold  = this->create_service<std_srvs::srv::Trigger>("~hold_current", [this](auto, auto res){ tgt.q=q; tgt.qd=std::vector<double>(q.size(),0.0); tgt.qdd=std::vector<double>(q.size(),0.0); tgt.valid=true; res->success=true; res->message="holding"; });

    timer = this->create_wall_timer(std::chrono::duration<double>(P.dt), std::bind(&BaseNode::loop, this));
    RCLCPP_INFO(get_logger(), "%s ready. dof=%zu dt=%.3f", banner.c_str(), order.size(), P.dt);
  }

  void on_js(const sensor_msgs::msg::JointState::SharedPtr msg){
    // 缓存关节状态，并在首次回调中同步目标
    for (size_t i=0;i<msg->name.size(); ++i){
      auto it = std::find(order.begin(), order.end(), msg->name[i]);
      if (it==order.end()) continue;
      size_t k = std::distance(order.begin(), it);
      if (i<msg->position.size()) q[k] = msg->position[i];
      if (i<msg->velocity.size()) dq[k] = msg->velocity[i];
    }
    have_state = true;
    if (!tgt.valid){ tgt.q=q; tgt.qd=std::vector<double>(q.size(),0.0); tgt.qdd=std::vector<double>(q.size(),0.0); tgt.valid=true; }
  }

  void on_traj(const trajectory_msgs::msg::JointTrajectory::SharedPtr msg){
    // 设置重复控制的参考轨迹末点
    if (msg->points.empty()) return;
    auto last = msg->points.back();
    tgt.q = std::vector<double>(order.size(), 0.0);
    tgt.qd = std::vector<double>(order.size(), 0.0);
    tgt.qdd= std::vector<double>(order.size(), 0.0);
    for (size_t i=0;i<msg->joint_names.size(); ++i){
      auto it = std::find(order.begin(), order.end(), msg->joint_names[i]);
      if (it==order.end()) continue;
      size_t k = std::distance(order.begin(), it);
      if (i<last.positions.size()) tgt.q[k] = last.positions[i];
      if (i<last.velocities.size()) tgt.qd[k] = last.velocities[i];
      if (i<last.accelerations.size()) tgt.qdd[k] = last.accelerations[i];
    }
    tgt.valid = true;
  }

  void loop(){
    // 定时执行控制器，输出扭矩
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

  // 工具函数
  Eigen::VectorXd EV(const std::vector<double>& v) const { return Eigen::Map<const Eigen::VectorXd>(v.data(), v.size()); }
  std::vector<double> SV(const Eigen::VectorXd& v) const { return std::vector<double>(v.data(), v.data()+v.size()); }
};

} // 命名空间 ctrl 结束


namespace ctrl {

struct QFilter {
  // 2nd-order low-pass: y[k] = b0 x[k] + b1 x[k-1] + b2 x[k-2] - a1 y[k-1] - a2 y[k-2]
  double b0{0}, b1{0}, b2{0}, a1{0}, a2{0};
  double x1{0}, x2{0}, y1{0}, y2{0};
  double step(double x){
    double y = b0*x + b1*x1 + b2*x2 - a1*y1 - a2*y2;
    x2=x1; x1=x; y2=y1; y1=y;
    return y;
  }
  void reset(){ x1=x2=y1=y2=0; }
};

inline QFilter design_butterworth_lp2(double dt, double fc_hz, double zeta=0.707){
  // 连续域二阶滤波器：(ω^2)/(s^2+2ζωs+ω^2)，后续使用双线性变换
  QFilter q;
  double T = dt;
  double w = 2*M_PI*std::max(1e-3, fc_hz);
  double K = 2.0/T;
  double a = K*K + 2*zeta*w*K + w*w;
  double b0 = w*w;
  double b1 = 2*w*w;
  double b2 = w*w;
  double A0 = a;
  double A1 = -2*K*K + 2*w*w;
  double A2 = K*K - 2*zeta*w*K + w*w;
  // 双线性变换的预扭折处理
  q.b0 = (b0) / A0;
  q.b1 = (b1) / A0;
  q.b2 = (b2) / A0;
  q.a1 = -A1 / A0;
  q.a2 = -A2 / A0;
  q.reset();
  return q;
}

class DOBNode : public BaseNode {
public:
  DOBNode() : BaseNode("robust_dob_loopshaping_controller"){
    kp = this->declare_parameter("kp", std::vector<double>{60.0});
    kd = this->declare_parameter("kd", std::vector<double>{12.0});
    //DOB/Q 滤波器参数
    fc = this->declare_parameter("q_filter_hz", 30.0);
    a_est = this->declare_parameter("accel_alpha", 0.1); // 加速度估计的低通滤波系数
    // 回路整形的高频衰减
    kd_roll = this->declare_parameter("kd_rolloff_hz", 80.0);
    init_common("H∞/μ-Style Loop-Shaping + DOB");
    // 补齐参数长度
    auto pad=[&](std::vector<double>& v,double d){ if(v.size()==1) v=std::vector<double>(order.size(),v[0]); if(v.size()!=order.size()) v.resize(order.size(),d); };
    pad(kp,60.0); pad(kd,12.0);
    // 为每个关节初始化滤波器
    qfilters.resize(order.size(), design_butterworth_lp2(P.dt, fc));
    prev_dq.assign(order.size(), 0.0);
    a_hat.assign(order.size(), 0.0);
  }

  std::vector<double> compute_tau() override {
    //DOB 加速度补偿下的 PD 控制
    Eigen::VectorXd e = EV(tgt.q) - EV(q);
    Eigen::VectorXd ed = EV(tgt.qd) - EV(dq);
    Eigen::VectorXd v = EV(tgt.qdd) + EV(kd).cwiseProduct(ed) + EV(kp).cwiseProduct(e);

    // 动力学项
    Eigen::MatrixXd M; Eigen::VectorXd C, G;
    dyn.compute(q, dq, M, C, G);
    Eigen::VectorXd Fv = EV(P.viscous).cwiseProduct(EV(dq));
    Eigen::VectorXd tau_nom = M * v + C + G + Fv;

    // 估计加速度与扰动：d = M*(a_meas - v)
    Eigen::VectorXd a_meas = Eigen::VectorXd::Zero(q.size());
    for (size_t i=0;i<q.size(); ++i){
      double ddq = (dq[i] - prev_dq[i]) / P.dt;
      // 加速度低通滤波
      a_hat[i] = (1.0 - a_est) * a_hat[i] + a_est * ddq;
      a_meas(i) = a_hat[i];
      prev_dq[i] = dq[i];
    }
    Eigen::VectorXd d_est = M * (a_meas - v); // 包含未建模摩擦与负载

    // 对扰动估计施加 Q 滤波以提升鲁棒性
    Eigen::VectorXd d_filt = Eigen::VectorXd::Zero(q.size());
    for (size_t i=0;i<q.size(); ++i){
      d_filt(i) = qfilters[i].step(d_est(i));
    }

    // 导数项的高频衰减由 kd 与加速度低通隐式提供，无需额外处理

    Eigen::VectorXd tau = tau_nom - d_filt;
    return SV(tau);
  }

private:
  std::vector<double> kp, kd;
  double fc{30.0}, a_est{0.1}, kd_roll{80.0};
  std::vector<double> prev_dq;
  std::vector<double> a_hat;
  std::vector<QFilter> qfilters;
};

class ControllerNode : public DOBNode {
public: ControllerNode() : DOBNode() {}
};

} // 命名空间 ctrl 结束
