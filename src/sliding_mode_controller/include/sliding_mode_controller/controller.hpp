// 作者: pj（联系: 1757853547@qq.com）
// 功能: 定义滑模控制器的 ROS2 节点基类与具体 SMC/STA 控制策略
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
#include <kdl/chainjnttojacsolver.hpp>
#include <kdl/tree.hpp>
#include <kdl_parser/kdl_parser.hpp>
#include <urdf_parser/urdf_parser.h>
#include <Eigen/Dense>

namespace core {

// 控制参数：增益、摩擦、积分限幅等
struct Params {
  double dt{0.005};
  std::vector<double> kp, kd, ki;
  std::vector<double> torque_limit;
  std::vector<double> viscous;      // 粘性摩擦系数 Nm·s/rad
  bool use_integral{false};
  double integrator_limit{5.0};
  double target_hold_s{0.0};
};

// 基于 KDL 的动力学模型，提供 M/C/G 计算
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

  // 计算质量矩阵 M、科氏项 C 与重力项 G
  void compute(const std::vector<double>& q, const std::vector<double>& dq,
               Eigen::MatrixXd& M, Eigen::VectorXd& C, Eigen::VectorXd& G){
    if (!dyn_){
      size_t n = q.size();
      M = Eigen::MatrixXd::Identity(n, n);
      C = Eigen::VectorXd::Zero(n);
      G = Eigen::VectorXd::Zero(n);
      return;
    }
    const size_t n = dof_;
    KDL::JntArray qk(n), dqk(n);
    for (size_t i=0;i<n;++i){
      qk(i) = (i<q.size()? q[i] : 0.0);
      dqk(i)= (i<dq.size()? dq[i]: 0.0);
    }
    KDL::JntSpaceInertiaMatrix Mk(n); KDL::JntArray Ck(n), Gk(n);
    dyn_->JntToMass(qk, Mk);
    dyn_->JntToCoriolis(qk, dqk, Ck);
    dyn_->JntToGravity(qk, Gk);
    M = Eigen::MatrixXd::Zero(n, n);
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

// 目标数据结构，含位置/速度/加速度
struct Target {
  std::vector<double> q, qd, qdd;
  bool valid{false};
};

// 控制节点基类，处理参数、订阅与定时循环
class BaseController : public rclcpp::Node {
public:
  explicit BaseController(const std::string& name) : rclcpp::Node(name) {}

protected:
  Params p;
  Dyn dyn;
  std::string base_link{"base_link"}, tip_link{"tool0"};
  std::string state_topic{"/joint_states"};
  std::string torque_topic{"torque_cmd"};

  std::vector<std::string> order;        // 关节名称顺序
  std::vector<double> q, dq, integ;      // 当前关节状态与积分量
  Target tgt;
  bool have_state{false}, estop{false};

  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub_js;
  rclcpp::Subscription<trajectory_msgs::msg::JointTrajectory>::SharedPtr sub_traj;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr pub_tau;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_estop, srv_hold;
  rclcpp::TimerBase::SharedPtr timer;

  void init_common(const std::string& ctrl_name){
    // 声明与读取通用参数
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
      RCLCPP_WARN(this->get_logger(), "KDL init 失败，使用单位惯量与零补偿。");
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

    q.assign(n, 0.0); dq.assign(n, 0.0); integ.assign(n, 0.0);

    pub_tau = this->create_publisher<std_msgs::msg::Float64MultiArray>(torque_topic, 10);
    sub_js = this->create_subscription<sensor_msgs::msg::JointState>(
      state_topic, 50, std::bind(&BaseController::on_js, this, std::placeholders::_1));
    sub_traj = this->create_subscription<trajectory_msgs::msg::JointTrajectory>(
      "~joint_target", 10, std::bind(&BaseController::on_traj, this, std::placeholders::_1));
    srv_estop = this->create_service<std_srvs::srv::Trigger>(
      "~estop", [this](auto, auto res){ estop = true; res->success=true; res->message="estop"; });
    srv_hold = this->create_service<std_srvs::srv::Trigger>(
      "~hold_current", [this](auto, auto res){
        tgt.q = q;
        tgt.qd = std::vector<double>(q.size(), 0.0);
        tgt.qdd = std::vector<double>(q.size(), 0.0);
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
    // 将反馈映射到内部关节顺序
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
      tgt.qd = std::vector<double>(q.size(), 0.0);
      tgt.qdd = std::vector<double>(q.size(), 0.0);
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
    std_msgs::msg::Float64MultiArray m;
    m.data = tau;
    pub_tau->publish(m);
  }

  virtual std::vector<double> compute_tau() = 0;

  void loop(){
    if (!have_state) return;
    std::vector<double> tau = estop ? std::vector<double>(q.size(), 0.0) : compute_tau();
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

// === 控制器具体实现：支持 SMC 与 STA 模式 ===
class SMC : public BaseController {
public:
  SMC() : BaseController("sliding_mode_controller"){
    this->declare_parameter("lambda", std::vector<double>{5.0});
    this->declare_parameter("ks", std::vector<double>{2.0});    // SMC 增益
    this->declare_parameter("phi", std::vector<double>{0.05});  // 饱和边界层
    this->declare_parameter("mode", std::string("SMC"));        // "SMC" 或 "STA"
    this->declare_parameter("k1_sta", std::vector<double>{1.0});
    this->declare_parameter("k2_sta", std::vector<double>{1.0});
    this->get_parameter("lambda", lambda);
    this->get_parameter("ks", ks);
    this->get_parameter("phi", phi);
    this->get_parameter("mode", mode);
    this->get_parameter("k1_sta", k1_sta);
    this->get_parameter("k2_sta", k2_sta);
    init_common("Sliding Mode");
    auto pad = [&](std::vector<double>& v, double d){
      if (v.size()==1) v = std::vector<double>(order.size(), v[0]);
      if (v.size()!=order.size()) v.resize(order.size(), d);
    };
    pad(lambda, 5.0); pad(ks, 2.0); pad(phi, 0.05);
    pad(k1_sta, 1.0); pad(k2_sta, 1.0);
    u2_sta.assign(order.size(), 0.0);
  }

  std::vector<double> compute_tau() override {
    Eigen::MatrixXd M; Eigen::VectorXd C, G;
    dyn.compute(q, dq, M, C, G);
    Eigen::VectorXd qv = EV(q), dqv = EV(dq);
    Eigen::VectorXd qd = EV(tgt.q), dqd = EV(tgt.qd), ddqd = EV(tgt.qdd);

    // 滑模面 s = (dq - dq_d) + Λ (q - q_d)
    Eigen::VectorXd s = (dqv - dqd) + EV(lambda).cwiseProduct(qv - qd);
    Eigen::VectorXd a_eq = ddqd - EV(lambda).cwiseProduct(dqv - dqd);
    Eigen::VectorXd a_sw = Eigen::VectorXd::Zero(s.size());

    if (mode == "STA"){
      // Super-Twisting 算法
      for (int i=0;i<s.size(); ++i){
        double si = s(i);
        double sign = (si>0) - (si<0);
        double root = std::sqrt(std::fabs(si) + 1e-9);
        a_sw(i) = -k1_sta[i]*root*sign + u2_sta[i];
        double u2_dot = -k2_sta[i]*sign;
        u2_sta[i] += u2_dot * p.dt;
      }
    }else{
      // 经典滑模控制，使用饱和函数避免抖振
      for (int i=0;i<s.size(); ++i){
        double si = s(i);
        double ph = std::max(1e-6, phi[i]);
        double sat = std::clamp(si / ph, -1.0, 1.0);
        a_sw(i) = -ks[i] * sat;
      }
    }

    Eigen::VectorXd qdd_ref = a_eq + a_sw;
    Eigen::VectorXd Fv = EV(p.viscous).cwiseProduct(dqv);
    Eigen::VectorXd tau = M * qdd_ref + C + G + Fv;
    return SV(tau);
  }

private:
  std::vector<double> lambda, ks, phi;
  std::string mode{"SMC"};
  std::vector<double> k1_sta, k2_sta;
  std::vector<double> u2_sta; // STA 的积分项
};

class ControllerNode : public SMC {
public:
  ControllerNode() : SMC() {}
};

} // 命名空间 core 结束
