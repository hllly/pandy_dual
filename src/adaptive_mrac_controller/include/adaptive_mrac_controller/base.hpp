// 作者: hll（联系: 1757853547@qq.com）
// 功能: 自适应 MRAC 控制器的公共节点基类与控制策略实现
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
  std::vector<double> viscous;      // 粘性摩擦系数（Nm·s/rad）
  std::vector<double> torque_limit; // 扭矩限制（Nm）
};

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

  // ROS 通信资源
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub_js;
  rclcpp::Subscription<trajectory_msgs::msg::JointTrajectory>::SharedPtr sub_traj;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr pub_tau;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_estop, srv_hold;
  rclcpp::TimerBase::SharedPtr timer;

  void init_common(const std::string& banner){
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
      RCLCPP_WARN(get_logger(), "KDL 动力学初始化失败，使用单位惯量与零补偿。");
    }
    size_t n = dyn.dof()>0? dyn.dof(): 6;
    order = dyn.joint_names();
    if (order.empty()){ order = std::vector<std::string>(n); for (size_t i=0;i<n; ++i) order[i] = "joint"+std::to_string(i+1); }

    auto pad=[&](std::vector<double>& v, double d){
      if (v.empty()) v.resize(n, d);
      if (v.size()==1) v=std::vector<double>(n, v[0]);
      if (v.size()!=n) v.resize(n, v.back());
    };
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

  // 辅助转换：std::vector 与 Eigen 互转
  Eigen::VectorXd EV(const std::vector<double>& v) const { return Eigen::Map<const Eigen::VectorXd>(v.data(), v.size()); }
  std::vector<double> SV(const Eigen::VectorXd& v) const { return std::vector<double>(v.data(), v.data()+v.size()); }
};

} // namespace ctrl


namespace ctrl {

class MRACNode : public BaseNode {
public:
  MRACNode() : BaseNode("adaptive_mrac_controller"){
    // 控制增益
    kp = this->declare_parameter("kp", std::vector<double>{80.0});
    kd = this->declare_parameter("kd", std::vector<double>{16.0});
    lam = this->declare_parameter("lambda", std::vector<double>{10.0}); // dq_r 的滤波系数
    // 自适应增益
    gamma_fv = this->declare_parameter("gamma_fv", std::vector<double>{5.0});
    gamma_fc = this->declare_parameter("gamma_fc", std::vector<double>{1.0});
    gamma_tau0 = this->declare_parameter("gamma_tau0", std::vector<double>{0.5});
    // 泄露与投影上界
    leak = this->declare_parameter("leak", 0.01);
    max_fv = this->declare_parameter("max_fv", 5.0);
    max_fc = this->declare_parameter("max_fc", 10.0);
    max_tau0 = this->declare_parameter("max_tau0", 20.0);
    init_common("Adaptive MRAC/Inverse");
    // pad to dof
    auto pad=[&](std::vector<double>& v,double d){
      if(v.size()==1) v=std::vector<double>(order.size(),v[0]);
      if(v.size()!=order.size()) v.resize(order.size(),d);
    };
    pad(kp,80.0); pad(kd,16.0); pad(lam,10.0);
    pad(gamma_fv,5.0); pad(gamma_fc,1.0); pad(gamma_tau0,0.5);
    fv_hat.assign(order.size(), 0.0);
    fc_hat.assign(order.size(), 0.0);
    tau0_hat.assign(order.size(), 0.0);
    dq_r.assign(order.size(), 0.0);
  }

  std::vector<double> compute_tau() override {
    // Slotine-Li 风格的参考速度 dq_r = dq_d - Λ·(q - q_d)
    Eigen::VectorXd e = EV(tgt.q) - EV(q);
    Eigen::VectorXd ed = EV(tgt.qd) - EV(dq);
    for (size_t i=0;i<dq_r.size(); ++i){
      dq_r[i] = tgt.qd[i] - lam[i]* (q[i] - tgt.q[i]);
    }
    // 滤波误差量 s = dq - dq_r
    Eigen::VectorXd s = EV(dq) - EV(dq_r);

    // 名义加速度指令
    Eigen::VectorXd v = EV(tgt.qdd) + EV(kd).cwiseProduct(ed) + EV(kp).cwiseProduct(e);

    Eigen::MatrixXd M; Eigen::VectorXd C, G;
    dyn.compute(q, dq, M, C, G);

    // 自适应补偿项：粘性、库仑摩擦与偏置扭矩
    Eigen::VectorXd Fv = EV(fv_hat).cwiseProduct(EV(dq));
    Eigen::VectorXd Fc = EV(fc_hat).cwiseProduct(EV(dq).unaryExpr([](double x){ return (x>0)-(x<0); }));
    Eigen::VectorXd Tau0 = EV(tau0_hat);

    Eigen::VectorXd tau = M * v + C + G + Fv + Fc + Tau0;

    // 参数更新：θ_dot = -Γ·φ·s，并加入泄漏与投影
    for (size_t i=0;i<q.size(); ++i){
      double si = s(i);
      double phi_v = dq[i];
      double phi_c = (dq[i]>0)-(dq[i]<0);
      double phi_0 = 1.0;
      fv_hat[i] += (-gamma_fv[i] * phi_v * si - leak*fv_hat[i]) * P.dt;
      fc_hat[i] += (-gamma_fc[i] * phi_c * si - leak*fc_hat[i]) * P.dt;
      tau0_hat[i] += (-gamma_tau0[i] * phi_0 * si - leak*tau0_hat[i]) * P.dt;
      fv_hat[i] = std::clamp(fv_hat[i], -max_fv, max_fv);
      fc_hat[i] = std::clamp(fc_hat[i], -max_fc, max_fc);
      tau0_hat[i] = std::clamp(tau0_hat[i], -max_tau0, max_tau0);
    }

    return SV(tau);
  }

private:
  std::vector<double> kp, kd, lam;
  std::vector<double> gamma_fv, gamma_fc, gamma_tau0;
  double leak{0.01}, max_fv{5.0}, max_fc{10.0}, max_tau0{20.0};
  std::vector<double> fv_hat, fc_hat, tau0_hat, dq_r;
};

class ControllerNode : public MRACNode {
public: ControllerNode() : MRACNode() {}
};

} // 命名空间 ctrl 结束
