// 作者: pj（联系: 1757853547@qq.com）
// 功能: 人机交互阻抗控制器的公共工具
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

} // 命名空间 common 结束

namespace phri_impedance_controller {
// (same as prepared earlier)

class Node : public rclcpp::Node {
public:
  Node(): rclcpp::Node("phri_impedance_controller"){
    // 参数读取
    this->declare_parameter("dt", dt);
    this->declare_parameter("base_link", base_link);
    this->declare_parameter("tip_link", tip_link);
    this->declare_parameter("Kp", std::vector<double>{200,200,200, 10,10,10});
    this->declare_parameter("Kd", std::vector<double>{30,30,30, 3,3,3});
    this->declare_parameter("force_limit", std::vector<double>{30,30,30, 10,10,10});
    this->declare_parameter("torque_limit", std::vector<double>{50.0});
    this->declare_parameter("use_wrench", use_wrench);
    this->declare_parameter("wrench_topic", wrench_topic);
    this->declare_parameter("posture_kp", posture_kp);
    this->declare_parameter("posture_kd", posture_kd);
    this->get_parameter("dt", dt);
    this->get_parameter("base_link", base_link);
    this->get_parameter("tip_link", tip_link);
    Kp = this->get_parameter("Kp").as_double_array();
    Kd = this->get_parameter("Kd").as_double_array();
    Flim = this->get_parameter("force_limit").as_double_array();
    torq_lim = this->get_parameter("torque_limit").as_double_array();
    if (torq_lim.size()==1) torq_lim = std::vector<double>(6, torq_lim[0]);
    this->get_parameter("use_wrench", use_wrench);
    this->get_parameter("wrench_topic", wrench_topic);
    this->get_parameter("posture_kp", posture_kp);
    this->get_parameter("posture_kd", posture_kd);

    std::string urdf_xml = this->declare_parameter("robot_description", std::string(""));
    this->get_parameter("robot_description", urdf_xml);
    if (!dyn.init_from_urdf(urdf_xml, base_link, tip_link)){
      RCLCPP_WARN(get_logger(), "KDL init failed; using identity dyn.");
    }
    n = dyn.dof()>0? dyn.dof(): 6;
    names = dyn.joint_names(); if (names.empty()){ names.resize(n); for (size_t i=0;i<n; ++i) names[i]="joint"+std::to_string(i+1); }

    q.assign(n,0.0); dq.assign(n,0.0);
    posture = Eigen::VectorXd::Zero(n);

    // 初始化输入输出
    sub_js = this->create_subscription<sensor_msgs::msg::JointState>("/joint_states", 50, std::bind(&Node::on_js, this, std::placeholders::_1));
    sub_tar = this->create_subscription<geometry_msgs::msg::PoseStamped>("target_pose", 10, std::bind(&Node::on_target, this, std::placeholders::_1));
    if (use_wrench) sub_wrench = this->create_subscription<geometry_msgs::msg::WrenchStamped>(wrench_topic, 10, std::bind(&Node::on_wrench, this, std::placeholders::_1));
    pub_tau = this->create_publisher<std_msgs::msg::Float64MultiArray>("torque_cmd", 10);
    pub_tip = this->create_publisher<geometry_msgs::msg::PoseStamped>("ee_pose", 10);
    srv_hold = this->create_service<std_srvs::srv::Trigger>("hold_current", [this](auto, auto res){ hold_current(); res->success=true; res->message="hold"; });
    srv_estop= this->create_service<std_srvs::srv::Trigger>("estop", [this](auto, auto res){ estop=true; res->success=true; res->message="estop"; });

    timer = this->create_wall_timer(std::chrono::duration<double>(dt), std::bind(&Node::step, this));
    RCLCPP_INFO(get_logger(), "phri_impedance_controller ready. dof=%zu", n);
  }

private:
  common::Dyn dyn;
  size_t n{6};
  double dt{0.002};
  std::string base_link{"base_link"}, tip_link{"tool0"};
  std::vector<std::string> names;
  std::vector<double> Kp, Kd, Flim, torq_lim;
  bool use_wrench{false}; std::string wrench_topic{"/ft_sensor"};
  double posture_kp{1.0}, posture_kd{0.1};

  std::vector<double> q,dq;
  Eigen::VectorXd posture;
  geometry_msgs::msg::PoseStamped target; bool have_target{false};
  Eigen::Matrix<double,6,1> wrench_meas = Eigen::Matrix<double,6,1>::Zero();
  bool have_wrench{false}, estop{false};

  // 通信句柄
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub_js;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr sub_tar;
  rclcpp::Subscription<geometry_msgs::msg::WrenchStamped>::SharedPtr sub_wrench;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr pub_tau;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pub_tip;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_hold, srv_estop;
  rclcpp::TimerBase::SharedPtr timer;

  void on_js(const sensor_msgs::msg::JointState::SharedPtr msg){
    // 缓存关节状态，首帧时锁定目标
    if (msg->position.size()<n) return;
    for (size_t i=0;i<n; ++i){
      q[i]=msg->position[i];
      if (i<msg->velocity.size()) dq[i]=msg->velocity[i];
    }
    if (!have_target) hold_current();
  }
  void on_target(const geometry_msgs::msg::PoseStamped::SharedPtr msg){ target=*msg; have_target=true; }
  void on_wrench(const geometry_msgs::msg::WrenchStamped::SharedPtr msg){
    // 记录力传感器读数，用于柔顺调节
    wrench_meas << msg->wrench.force.x, msg->wrench.force.y, msg->wrench.force.z,
                    msg->wrench.torque.x, msg->wrench.torque.y, msg->wrench.torque.z;
    have_wrench=true;
  }
  void hold_current(){
    Eigen::Vector3d p; Eigen::Matrix3d R; Eigen::MatrixXd J;
    dyn.compute_fk_jac(q, p, R, J);
    geometry_msgs::msg::PoseStamped pose; pose.header.frame_id="base"; pose.pose = common::toPoseMsg(p,R);
    target=pose; have_target=true;
    posture = Eigen::Map<const Eigen::VectorXd>(q.data(), n);
  }

  void step(){
    if (estop){ publish_zero(); return; }
    // 计算末端位姿与雅可比
    Eigen::Vector3d p; Eigen::Matrix3d R; Eigen::MatrixXd J;
    dyn.compute_fk_jac(q, p, R, J);
    geometry_msgs::msg::PoseStamped tip; tip.header.frame_id="base"; tip.pose=common::toPoseMsg(p,R);
    pub_tip->publish(tip);

    // 构造末端期望位姿
    Eigen::Vector3d pd(target.pose.position.x, target.pose.position.y, target.pose.position.z);
    Eigen::Matrix3d Rd = Eigen::Quaterniond(target.pose.orientation.w, target.pose.orientation.x, target.pose.orientation.y, target.pose.orientation.z).normalized().toRotationMatrix();
    Eigen::Matrix<double,6,1> e = common::poseError(p,R,pd,Rd);
    Eigen::VectorXd twist = J * Eigen::Map<const Eigen::VectorXd>(dq.data(), n);

    // 计算阻抗力
    Eigen::Matrix<double,6,1> Kp6; for (int i=0;i<6; ++i) Kp6(i) = (i<(int)Kp.size()? Kp[i] : Kp.back());
    Eigen::Matrix<double,6,1> Kd6; for (int i=0;i<6; ++i) Kd6(i) = (i<(int)Kd.size()? Kd[i] : Kd.back());
    Eigen::Matrix<double,6,1> Fl6; for (int i=0;i<6; ++i) Fl6(i) = (i<(int)Flim.size()? Flim[i] : Flim.back());

    Eigen::Matrix<double,6,1> F = Kp6.asDiagonal()*e - Kd6.asDiagonal()*twist;

    // 限制力/力矩
    for (int i=0;i<6; ++i){
      if (F(i) >  Fl6(i)) F(i) =  Fl6(i);
      if (F(i) < -Fl6(i)) F(i) = -Fl6(i);
    }
    if (use_wrench && have_wrench){
      for (int i=0;i<3; ++i){
        double ratio = std::min(1.0, std::abs(wrench_meas(i)) / std::max(1e-6, Fl6(i)));
        F(i) *= (1.0 - 0.8*ratio);
      }
    }

    // 输出关节力矩
    Eigen::MatrixXd M; Eigen::VectorXd C, G;
    dyn.compute_dyn(q, dq, M, C, G);
    Eigen::VectorXd tau = J.transpose() * F + C + G;
    // 姿态阻尼
    Eigen::VectorXd qv = Eigen::Map<const Eigen::VectorXd>(q.data(), n);
    Eigen::VectorXd dqv= Eigen::Map<const Eigen::VectorXd>(dq.data(), n);
    tau += (-posture_kp * (qv - posture) - posture_kd * dqv);

    // 力矩限幅（长度不足时重复末项）
    for (size_t i=0;i<n; ++i){
      double lim = torq_lim[std::min(i, torq_lim.size()-1)];
      tau(i) = std::clamp(tau(i), -lim, lim);
    }

    // 发布结果
    std_msgs::msg::Float64MultiArray out; out.data.resize(n);
    for (size_t i=0;i<n; ++i) out.data[i]=tau(i);
    pub_tau->publish(out);
  }

  void publish_zero(){
    std_msgs::msg::Float64MultiArray out; out.data.assign(n,0.0); pub_tau->publish(out);
  }
};
} // 命名空间 phri_impedance_controller 结束
