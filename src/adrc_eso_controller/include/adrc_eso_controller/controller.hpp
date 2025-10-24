// 作者: hll（联系: 1757853547@qq.com）
// 功能: 自抗扰控制（ADRC）节点的基础框架与 ESO 观测器实现
#pragma once

#include <algorithm>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>
#include <kdl/chain.hpp>
#include <kdl/chaindynparam.hpp>
#include <kdl/tree.hpp>
#include <kdl_parser/kdl_parser.hpp>
#include <urdf_parser/urdf_parser.h>
#include <Eigen/Dense>

namespace core {

struct Params {
  double dt{0.005};
  std::vector<double> kp, kd, ki;
  std::vector<double> torque_limit;
  std::vector<double> viscous;      // 粘性摩擦系数 Nm·s/rad
  bool use_integral{false};
  double integrator_limit{5.0};
  double target_hold_s{0.0};
};

// 简易动力学模块，仅需质量矩阵与重力项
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

  void compute(const std::vector<double>& q, const std::vector<double>& dq,
               Eigen::MatrixXd& M, Eigen::VectorXd& C, Eigen::VectorXd& G){
    if (!dyn_){
      size_t n = q.size();
      M = Eigen::MatrixXd::Identity(n,n);
      C = Eigen::VectorXd::Zero(n);
      G = Eigen::VectorXd::Zero(n);
      return;
    }
    const size_t n = dof_;
    KDL::JntArray qk(n), dqk(n);
    for (size_t i=0;i<n;++i){
      qk(i) = (i<q.size()? q[i]:0.0);
      dqk(i)= (i<dq.size()? dq[i]:0.0);
    }
    KDL::JntSpaceInertiaMatrix Mk(n); KDL::JntArray Ck(n), Gk(n);
    dyn_->JntToMass(qk, Mk);
    dyn_->JntToCoriolis(qk, dqk, Ck);
    dyn_->JntToGravity(qk, Gk);
    M = Eigen::MatrixXd::Zero(n,n);
    for (size_t r=0;r<n; ++r) for (size_t c=0;c<n; ++c) M(r,c) = Mk(r,c);
    C = Eigen::VectorXd(n); for (size_t i=0;i<n;++i) C(i) = Ck(i);
    G = Eigen::VectorXd(n); for (size_t i=0;i<n;++i) G(i) = Gk(i);
  }

private:
  KDL::Tree tree_;
  KDL::Chain chain_;
  std::unique_ptr<KDL::ChainDynParam> dyn_;
  KDL::Vector grav_;
  size_t dof_{0};
  std::vector<std::string> joint_names_;
};

struct Target {
  std::vector<double> q, qd, qdd;
  bool valid{false};
};

// 基础控制节点，封装参数读取、话题交互与定时循环
class BaseController : public rclcpp::Node {
public:
  explicit BaseController(const std::string& name) : rclcpp::Node(name) {}

protected:
  Params p;
  Dyn dyn;
  std::string base_link{"base_link"}, tip_link{"tool0"};
  std::string state_topic{"/joint_states"};
  std::string torque_topic{"torque_cmd"};

  std::vector<std::string> order;
  std::vector<double> q, dq, integ;
  Target tgt;
  bool have_state{false}, estop{false};

  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub_js;
  rclcpp::Subscription<trajectory_msgs::msg::JointTrajectory>::SharedPtr sub_traj;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr pub_tau;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_estop, srv_hold;
  rclcpp::TimerBase::SharedPtr timer;

  void init_common(const std::string& ctrl_name){
    // 参数声明与读取
    this->declare_parameter("robot_description", std::string(""));
    this->declare_parameter("base_link", base_link);
    this->declare_parameter("tip_link", tip_link);
    this->declare_parameter("state_topic", state_topic);
    this->declare_parameter("torque_topic", torque_topic);
    this->declare_parameter("dt", p.dt);
    this->get_parameter("base_link", base_link);
    this->get_parameter("tip_link", tip_link);
    this->get_parameter("state_topic", state_topic);
    this->get_parameter("torque_topic", torque_topic);
    this->get_parameter("dt", p.dt);

    std::string urdf_xml; this->get_parameter("robot_description", urdf_xml);
    if (!dyn.init_from_urdf(urdf_xml, base_link, tip_link)){
      RCLCPP_WARN(this->get_logger(), "KDL 初始化失败，使用对角惯量与零补偿。");
    }
    size_t n = dyn.dof()>0 ? dyn.dof() : 6;
    order = dyn.joint_names();
    if (order.empty()){
      order = std::vector<std::string>(n);
      for (size_t i=0;i<n;++i) order[i] = "joint"+std::to_string(i+1);
    }
    auto pad = [&](std::vector<double>& v, double def){
      if (v.empty()) v.resize(n, def);
      if (v.size()==1) v = std::vector<double>(n, v[0]);
      if (v.size()!=n) v.resize(n, v.back());
    };
    p.kp = this->declare_parameter("kp", std::vector<double>{80.0});
    p.kd = this->declare_parameter("kd", std::vector<double>{16.0});
    p.ki = this->declare_parameter("ki", std::vector<double>{0.0});
    p.viscous = this->declare_parameter("viscous", std::vector<double>{0.0});
    p.torque_limit = this->declare_parameter("torque_limit", std::vector<double>{50.0});
    p.use_integral = this->declare_parameter("use_integral", false);
    p.integrator_limit = this->declare_parameter("integrator_limit", 5.0);
    pad(p.kp, 80.0); pad(p.kd, 16.0); pad(p.ki, 0.0);
    pad(p.viscous, 0.0); pad(p.torque_limit, 50.0);

    q.assign(n,0.0); dq.assign(n,0.0); integ.assign(n,0.0);

    pub_tau = this->create_publisher<std_msgs::msg::Float64MultiArray>(torque_topic, 10);
    sub_js = this->create_subscription<sensor_msgs::msg::JointState>(
      state_topic, 50, std::bind(&BaseController::on_js, this, std::placeholders::_1));
    sub_traj = this->create_subscription<trajectory_msgs::msg::JointTrajectory>(
      "~joint_target", 10, std::bind(&BaseController::on_traj, this, std::placeholders::_1));
    srv_estop = this->create_service<std_srvs::srv::Trigger>(
      "~estop", [this](auto, auto res){ estop=true; res->success=true; res->message="estop"; });
    srv_hold = this->create_service<std_srvs::srv::Trigger>(
      "~hold_current", [this](auto, auto res){
        tgt.q = q;
        tgt.qd = std::vector<double>(q.size(),0.0);
        tgt.qdd = std::vector<double>(q.size(),0.0);
        tgt.valid = true;
        res->success = true;
        res->message = "holding";
      });

    timer = this->create_wall_timer(
      std::chrono::duration<double>(p.dt),
      std::bind(&BaseController::loop, this));

    RCLCPP_INFO(this->get_logger(), "%s ready. dof=%zu dt=%.3f",
                ctrl_name.c_str(), order.size(), p.dt);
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
    if (!tgt.valid){
      tgt.q = q;
      tgt.qd = std::vector<double>(q.size(),0.0);
      tgt.qdd = std::vector<double>(q.size(),0.0);
      tgt.valid = true;
    }
  }

  void on_traj(const trajectory_msgs::msg::JointTrajectory::SharedPtr msg){
    if (msg->points.empty()) return;
    auto last = msg->points.back();
    tgt.q  = std::vector<double>(order.size(), 0.0);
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

  void publish_tau(const std::vector<double>& tau){
    std_msgs::msg::Float64MultiArray m; m.data = tau;
    pub_tau->publish(m);
  }

  virtual std::vector<double> compute_tau() = 0;

  void loop(){
    if (!have_state) return;
    std::vector<double> tau = estop ? std::vector<double>(q.size(),0.0) : compute_tau();
    for (size_t i=0;i<tau.size(); ++i){
      double lim = p.torque_limit[i];
      tau[i] = std::clamp(tau[i], -lim, lim);
    }
    publish_tau(tau);
  }

  Eigen::VectorXd EV(const std::vector<double>& v) const {
    return Eigen::Map<const Eigen::VectorXd>(v.data(), v.size());
  }
  std::vector<double> SV(const Eigen::VectorXd& v) const {
    return std::vector<double>(v.data(), v.data()+v.size());
  }
};

// === ADRC 控制器及 ESO 实现 ===
class ADRC : public BaseController {
public:
  ADRC() : BaseController("adrc_eso_controller") {
    this->declare_parameter("w0", std::vector<double>{60.0}); // ESO 带宽
    this->declare_parameter("b0", std::vector<double>{1.0});  // 输入增益估计
    this->declare_parameter("kp_adrc", std::vector<double>{150.0});
    this->declare_parameter("kd_adrc", std::vector<double>{30.0});
    this->get_parameter("w0", w0);
    this->get_parameter("b0", b0);
    this->get_parameter("kp_adrc", kp_adrc);
    this->get_parameter("kd_adrc", kd_adrc);
    init_common("ADRC/ESO");
    auto pad=[&](std::vector<double>& v,double d){
      if(v.size()==1) v=std::vector<double>(order.size(),v[0]);
      if(v.size()!=order.size()) v.resize(order.size(),d);
    };
    pad(w0,60.0); pad(b0,1.0); pad(kp_adrc,150.0); pad(kd_adrc,30.0);
    z1.assign(order.size(), 0.0);
    z2.assign(order.size(), 0.0);
    z3.assign(order.size(), 0.0);
    last_u.assign(order.size(), 0.0);
  }

  std::vector<double> compute_tau() override {
    Eigen::MatrixXd M; Eigen::VectorXd C, G;
    dyn.compute(q, dq, M, C, G);
    const size_t n = q.size();

    // 扩张状态观测器（ESO）更新
    for (size_t i=0;i<n; ++i){
      double beta1 = 3*w0[i];
      double beta2 = 3*w0[i]*w0[i];
      double beta3 = w0[i]*w0[i]*w0[i];
      double e = z1[i] - q[i];
      double z1_dot = z2[i] - beta1 * e;
      double z2_dot = z3[i] - beta2 * e + b0[i] * last_u[i];
      double z3_dot = - beta3 * e;
      z1[i] += z1_dot * p.dt;
      z2[i] += z2_dot * p.dt;
      z3[i] += z3_dot * p.dt;
    }

    // 基于观测状态的 ADRC 控制律
    Eigen::VectorXd qd_v  = EV(tgt.q);
    Eigen::VectorXd dqd_v = EV(tgt.qd);
    Eigen::VectorXd ddqd_v= EV(tgt.qdd);
    Eigen::VectorXd z1v = EV(z1), z2v = EV(z2), z3v = EV(z3);
    Eigen::VectorXd b0v = EV(b0), kp = EV(kp_adrc), kd = EV(kd_adrc);
    Eigen::VectorXd u = (ddqd_v + kd.cwiseProduct(dqd_v - z2v)
                        + kp.cwiseProduct(qd_v - z1v) - z3v).cwiseQuotient(b0v);
    last_u = SV(u);

    Eigen::VectorXd Fv = EV(p.viscous).cwiseProduct(EV(dq));
    Eigen::VectorXd tau = M * u + C + G + Fv;
    return SV(tau);
  }

private:
  std::vector<double> w0, b0, kp_adrc, kd_adrc;
  std::vector<double> z1, z2, z3, last_u;
};

class ControllerNode : public ADRC {
public:
  ControllerNode() : ADRC() {}
};

} // 命名空间 core 结束
