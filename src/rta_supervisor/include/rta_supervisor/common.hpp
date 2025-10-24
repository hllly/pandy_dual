// 作者: hll（联系: 1757853547@qq.com）
// 功能: RTA 监督节点公共实现，融合安全/智能控制
#pragma once
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/wrench_stamped.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>

#include <kdl/tree.hpp>
#include <kdl/chain.hpp>
#include <kdl/chaindynparam.hpp>
#include <kdl/chainjnttojacsolver.hpp>
#include <kdl/chainfksolverpos_recursive.hpp>
#include <kdl_parser/kdl_parser.hpp>
#include <urdf_parser/urdf_parser.h>

#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <deque>

namespace common {

inline Eigen::Matrix3d hat(const Eigen::Vector3d& w){
  Eigen::Matrix3d W;
  W <<   0, -w(2),  w(1),
       w(2),    0, -w(0),
      -w(1), w(0),    0;
  return W;
}
inline Eigen::Matrix3d expm_so3(const Eigen::Vector3d& w){
  double th = w.norm();
  if (th < 1e-9) return Eigen::Matrix3d::Identity() + hat(w);
  Eigen::Vector3d a = w / th;
  Eigen::Matrix3d A = hat(a);
  return Eigen::Matrix3d::Identity() + std::sin(th)*A + (1-std::cos(th))*(A*A);
}
inline Eigen::Vector3d log_so3(const Eigen::Matrix3d& R){
  double cos_th = (R.trace() - 1.0)*0.5;
  cos_th = std::min(1.0, std::max(-1.0, cos_th));
  double th = std::acos(cos_th);
  if (th < 1e-9) return Eigen::Vector3d::Zero();
  Eigen::Vector3d w;
  w << R(2,1) - R(1,2), R(0,2) - R(2,0), R(1,0) - R(0,1);
  w *= 0.5 / std::sin(th);
  return th * w.normalized();
}
inline geometry_msgs::msg::Pose toPoseMsg(const Eigen::Vector3d& p, const Eigen::Matrix3d& R){
  Eigen::Quaterniond q(R);
  geometry_msgs::msg::Pose pose;
  pose.position.x = p(0); pose.position.y = p(1); pose.position.z = p(2);
  pose.orientation.x = q.x(); pose.orientation.y = q.y();
  pose.orientation.z = q.z(); pose.orientation.w = q.w();
  return pose;
}
inline Eigen::Matrix<double,6,1> poseError(const Eigen::Vector3d& p, const Eigen::Matrix3d& R,
                                           const Eigen::Vector3d& pd, const Eigen::Matrix3d& Rd){
  Eigen::Matrix<double,6,1> e;
  e.head<3>() = pd - p;
  e.tail<3>() = log_so3(R.transpose()*Rd);
  return e;
}

struct Dyn {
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

  void compute_fk_jac(const std::vector<double>& q, Eigen::Vector3d& p, Eigen::Matrix3d& R, Eigen::MatrixXd& J){
    const size_t n = dof_>0? dof_ : q.size();
    if (!fk_ || !jac_){
      p.setZero(); R.setIdentity(); J = Eigen::MatrixXd::Zero(6, n); return;
    }
    KDL::JntArray qk(n);
    for (size_t i=0;i<n;++i) qk(i) = (i<q.size()? q[i]:0.0);
    KDL::Frame fk;
    fk_->JntToCart(qk, fk);
    p = Eigen::Vector3d(fk.p.x(), fk.p.y(), fk.p.z());
    double x,y,z,w; fk.M.GetQuaternion(x,y,z,w);
    R = Eigen::Quaterniond(w,x,y,z).normalized().toRotationMatrix();
    KDL::Jacobian Jk(n); jac_->JntToJac(qk, Jk);
    J = Eigen::MatrixXd::Zero(6, n);
    for (size_t r=0;r<6; ++r) for (size_t c=0;c<n; ++c) J(r,c) = Jk(r,c);
  }

private:
  KDL::Tree tree_; KDL::Chain chain_;
  size_t dof_{0};
  std::vector<std::string> joint_names_;
  KDL::Vector grav_;
  std::unique_ptr<KDL::ChainDynParam> dyn_;
  std::unique_ptr<KDL::ChainFkSolverPos_recursive> fk_;
  std::unique_ptr<KDL::ChainJntToJacSolver> jac_;
};

} // namespace common

namespace rta_supervisor {

struct Obstacle { double x,y,z,r; };

class Node : public rclcpp::Node {
public:
  Node(): rclcpp::Node("rta_supervisor"){
    // 读取监督器参数：时间步长、风险阈值、障碍物等
    this->declare_parameter("dt", dt);
    this->declare_parameter("base_link", base_link);
    this->declare_parameter("tip_link", tip_link);
    this->declare_parameter("horizon_steps", horizon_steps);
    this->declare_parameter("risk_on", risk_on);
    this->declare_parameter("risk_off", risk_off);
    this->declare_parameter("force_limit", force_limit);
    this->declare_parameter("blend_rate", blend_rate);
    this->declare_parameter("fallback_mode", fallback_mode);
    this->declare_parameter("home_pose", std::vector<double>{0.4,0,0.2, 0,0,0,1});
    this->declare_parameter("obstacles", std::vector<double>{});
    this->get_parameter("dt", dt);
    this->get_parameter("base_link", base_link);
    this->get_parameter("tip_link", tip_link);
    this->get_parameter("horizon_steps", horizon_steps);
    this->get_parameter("risk_on", risk_on);
    this->get_parameter("risk_off", risk_off);
    this->get_parameter("force_limit", force_limit);
    this->get_parameter("blend_rate", blend_rate);
    this->get_parameter("fallback_mode", fallback_mode);
    auto flat = this->get_parameter("obstacles").as_double_array();
    for (size_t i=0;i+3<flat.size(); i+=4) obstacles.push_back({flat[i],flat[i+1],flat[i+2],flat[i+3]});
    home = this->get_parameter("home_pose").as_double_array();

    std::string urdf_xml = this->declare_parameter("robot_description", std::string(""));
    this->get_parameter("robot_description", urdf_xml);
    if (!dyn.init_from_urdf(urdf_xml, base_link, tip_link)){
      RCLCPP_WARN(get_logger(), "KDL init failed; using identity dyn.");
    }
    n = dyn.dof()>0? dyn.dof(): 6;
    names = dyn.joint_names(); if (names.empty()){ names.resize(n); for (size_t i=0;i<n; ++i) names[i]="joint"+std::to_string(i+1); }

    q.assign(n,0.0); dq.assign(n,0.0);
    tau_agent.assign(n,0.0); tau_safe.assign(n,0.0);

    sub_js = this->create_subscription<sensor_msgs::msg::JointState>("/joint_states", 50, std::bind(&Node::on_js, this, std::placeholders::_1));
    sub_agent = this->create_subscription<std_msgs::msg::Float64MultiArray>("agent_tau", 10, std::bind(&Node::on_agent, this, std::placeholders::_1));
    sub_safe  = this->create_subscription<std_msgs::msg::Float64MultiArray>("safe_tau", 10, std::bind(&Node::on_safe, this, std::placeholders::_1));
    sub_wrench= this->create_subscription<geometry_msgs::msg::WrenchStamped>("wrench", 10, std::bind(&Node::on_wrench, this, std::placeholders::_1));
    pub_tau = this->create_publisher<std_msgs::msg::Float64MultiArray>("torque_cmd", 10);
    pub_mode= this->create_publisher<std_msgs::msg::String>("mode", 10);
    timer = this->create_wall_timer(std::chrono::duration<double>(dt), std::bind(&Node::step, this));
    RCLCPP_INFO(get_logger(), "rta_supervisor ready. dof=%zu", n);
  }

private:
  common::Dyn dyn; size_t n{6}; double dt{0.005};
  std::string base_link{"base_link"}, tip_link{"tool0"};
  std::vector<std::string> names;
  int horizon_steps{40};
  double risk_on{1.0}, risk_off{0.4};
  double force_limit{80.0};
  double blend_rate{5.0};
  std::string fallback_mode{"impedance"};
  std::vector<double> home;
  std::vector<Obstacle> obstacles;

  std::vector<double> q,dq, tau_agent, tau_safe;
  Eigen::Matrix<double,6,1> wrench = Eigen::Matrix<double,6,1>::Zero();
  bool have_wrench{false};
  double alpha{0.0};
  bool in_safe{false};

  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub_js;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr sub_agent, sub_safe;
  rclcpp::Subscription<geometry_msgs::msg::WrenchStamped>::SharedPtr sub_wrench;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr pub_tau;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_mode;
  rclcpp::TimerBase::SharedPtr timer;

  void on_js(const sensor_msgs::msg::JointState::SharedPtr msg){
    // 更新关节状态缓冲
    if (msg->position.size()<n) return;
    for (size_t i=0;i<n; ++i){
      q[i]=msg->position[i];
      if (i<msg->velocity.size()) dq[i]=msg->velocity[i];
    }
  }
  void on_agent(const std_msgs::msg::Float64MultiArray::SharedPtr msg){
    // 智能控制器力矩
    if (msg->data.size()==n) tau_agent = msg->data;
  }
  void on_safe(const std_msgs::msg::Float64MultiArray::SharedPtr msg){
    // 安全控制器力矩
    if (msg->data.size()==n) tau_safe = msg->data;
  }
  void on_wrench(const geometry_msgs::msg::WrenchStamped::SharedPtr msg){
    wrench << msg->wrench.force.x, msg->wrench.force.y, msg->wrench.force.z,
               msg->wrench.torque.x, msg->wrench.torque.y, msg->wrench.torque.z;
    have_wrench=true;
  }

  double predict_min_h(const std::vector<double>& tau){
    std::vector<double> qk=q, dqk=dq;
    double hmin = 1e9;
    for (int k=0;k<horizon_steps; ++k){
      Eigen::MatrixXd M; Eigen::VectorXd C, G;
      dyn.compute_dyn(qk, dqk, M, C, G);
      Eigen::VectorXd ta = Eigen::Map<const Eigen::VectorXd>(tau.data(), n);
      Eigen::VectorXd qdd = M.ldlt().solve(ta - C - G);
      for (size_t i=0;i<n; ++i){
        dqk[i] += qdd(i)*dt;
        qk[i]  += dqk[i]*dt;
      }
      if (!obstacles.empty()){
        Eigen::Vector3d p; Eigen::Matrix3d R; Eigen::MatrixXd J;
        dyn.compute_fk_jac(qk, p, R, J);
        for (auto& o : obstacles){
          Eigen::Vector3d d = p - Eigen::Vector3d(o.x,o.y,o.z);
          double h = d.norm() - o.r;
          if (h < hmin) hmin = h;
        }
      }
    }
    if (obstacles.empty()) hmin = 1e9;
    return hmin;
  }

  std::vector<double> safe_impedance_tau(){
    Eigen::Vector3d p; Eigen::Matrix3d R; Eigen::MatrixXd J;
    dyn.compute_fk_jac(q, p, R, J);
    Eigen::Vector3d pd(home[0],home[1],home[2]);
    Eigen::Matrix3d Rd = Eigen::Matrix3d::Identity();
    Eigen::Matrix<double,6,1> e = common::poseError(p,R,pd,Rd);
    Eigen::Matrix<double,6,1> Kp; Kp << 80,80,80, 5,5,5;
    Eigen::Matrix<double,6,1> Kd; Kd << 20,20,20, 2,2,2;
    Eigen::VectorXd twist = J * Eigen::Map<const Eigen::VectorXd>(dq.data(), n);
    Eigen::Matrix<double,6,1> F = Kp.asDiagonal()*e - Kd.asDiagonal()*twist;
    Eigen::MatrixXd M; Eigen::VectorXd C,G; dyn.compute_dyn(q,dq,M,C,G);
    Eigen::VectorXd tau = J.transpose()*F + C + G;
    std::vector<double> out(n); for (size_t i=0;i<n; ++i) out[i]=tau(i);
    return out;
  }

  void step(){
    // 基于安全评估融合智能控制与安全控制
    double hmin_agent = predict_min_h(tau_agent);
    double risk_h = 0.0;
    if (hmin_agent < 0.05) risk_h = (0.05 - hmin_agent)/0.05;
    double fmag = have_wrench? wrench.head<3>().norm() : 0.0;
    double risk_f = std::max(0.0, (fmag - 0.5*force_limit) / (0.5*force_limit));
    double risk = std::max(risk_h, risk_f);

    if (!in_safe && risk > risk_on){ in_safe=true; }
    if (in_safe && risk < risk_off){ in_safe=false; }
    double alpha_target = in_safe? 1.0 : 0.0;
    alpha += (alpha_target - alpha) * std::min(1.0, blend_rate*dt);

    std::vector<double> tauS = tau_safe;
    bool all_zero = true; for (double v: tauS) if (std::abs(v) > 1e-12) { all_zero=false; break; }
    if (fallback_mode!="stop" && all_zero) tauS = safe_impedance_tau();

    std::vector<double> tau_out(n);
    for (size_t i=0;i<n; ++i){
      tau_out[i] = alpha * tauS[i] + (1.0 - alpha) * tau_agent[i];
    }

    std_msgs::msg::Float64MultiArray out; out.data = tau_out; pub_tau->publish(out);
    std_msgs::msg::String mode; mode.data = in_safe? "SAFE" : "LEARN"; pub_mode->publish(mode);
  }
};
} // 命名空间 rta_supervisor 结束
