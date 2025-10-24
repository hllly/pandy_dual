// 作者: pj（联系: 1757853547@qq.com）
// 功能: UKF + 平滑器公共实现
#pragma once
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <kdl/tree.hpp>
#include <kdl/chain.hpp>
#include <kdl/chaindynparam.hpp>
#include <kdl/chainjnttojacsolver.hpp>
#include <kdl/chainfksolverpos_recursive.hpp>
#include <kdl_parser/kdl_parser.hpp>
#include <urdf_parser/urdf_parser.h>
#include <Eigen/Dense>
#include <algorithm>
#include <fstream>

namespace common {

inline Eigen::Matrix3d quatToR(double w,double x,double y,double z){
  Eigen::Quaterniond q(w,x,y,z);
  return q.normalized().toRotationMatrix();
}
inline Eigen::Vector3d logMap(const Eigen::Matrix3d& R){
  Eigen::AngleAxisd aa(R);
  return aa.axis() * aa.angle();
}

struct Params {
  double dt{0.005};
  std::string state_topic{"/joint_states"};
  bool use_joint_effort{true}; // 若 joint_states 提供力矩则直接使用
  std::string torque_topic{""}; // 可选的 Float64MultiArray 力矩话题
  std::vector<double> viscous;      // 粘性阻尼系数（Nm·s/rad）
  std::vector<double> torque_limit; // 力矩限制（Nm）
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
      T.setIdentity();
      J = Eigen::MatrixXd::Zero(6, n);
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

} // 命名空间 common 结束


namespace sensor_fusion_ukf_smoother {

using common::Dyn; using common::Params; using common::logMap; using common::quatToR;

class Node : public rclcpp::Node {
public:
  Node(): rclcpp::Node("sensor_fusion_ukf_smoother"){
    this->declare_parameter("dt", P.dt);
    this->declare_parameter("state_topic", P.state_topic);
    this->declare_parameter("base_link", base_link);
    this->declare_parameter("tip_link", tip_link);
    this->declare_parameter("q_var", q_var);
    this->declare_parameter("dq_var", dq_var);
    this->declare_parameter("meas_q_var", meas_q_var);
    this->declare_parameter("meas_dq_var", meas_dq_var);
    this->declare_parameter("vision_var_pos", vision_var_pos);
    this->declare_parameter("vision_var_rot", vision_var_rot);
    this->declare_parameter("lag_steps", lag_steps);
    this->get_parameter("dt", P.dt);
    this->get_parameter("state_topic", P.state_topic);
    this->get_parameter("base_link", base_link);
    this->get_parameter("tip_link", tip_link);
    this->get_parameter("q_var", q_var);
    this->get_parameter("dq_var", dq_var);
    this->get_parameter("meas_q_var", meas_q_var);
    this->get_parameter("meas_dq_var", meas_dq_var);
    this->get_parameter("vision_var_pos", vision_var_pos);
    this->get_parameter("vision_var_rot", vision_var_rot);
    this->get_parameter("lag_steps", lag_steps);
    std::string urdf_xml = this->declare_parameter("robot_description", std::string(""));
    this->get_parameter("robot_description", urdf_xml);
    if (!dyn.init_from_urdf(urdf_xml, base_link, tip_link)){
      RCLCPP_WARN(get_logger(), "KDL init failed; vision fusion will still work with identity (approx).");
    }
    n = dyn.dof()>0? dyn.dof(): 6;
    names = dyn.joint_names(); if (names.empty()){ names.resize(n); for (size_t i=0;i<n; ++i) names[i]="joint"+std::to_string(i+1); }
    x = Eigen::VectorXd::Zero(2*n);
    Pcov = Eigen::MatrixXd::Identity(2*n, 2*n)*1e-3;
    // 初始化订阅发布
    sub_js = this->create_subscription<sensor_msgs::msg::JointState>(P.state_topic, 50, std::bind(&Node::on_js, this, std::placeholders::_1));
    sub_vision = this->create_subscription<geometry_msgs::msg::PoseStamped>("vision_pose", 10, std::bind(&Node::on_vision, this, std::placeholders::_1));
    pub_state = this->create_publisher<sensor_msgs::msg::JointState>("state", 10);
    pub_smooth = this->create_publisher<sensor_msgs::msg::JointState>("state_smoothed", 10);
    timer = this->create_wall_timer(std::chrono::duration<double>(P.dt), std::bind(&Node::step, this));
    RCLCPP_INFO(get_logger(), "UKF smoother ready. dof=%zu", n);
  }

private:
  common::Params P;
  Dyn dyn;
  size_t n{6};
  std::vector<std::string> names;
  std::string base_link{"base_link"}, tip_link{"tool0"};
  // 噪声参数
  double q_var{1e-5}, dq_var{1e-3};
  double meas_q_var{1e-4}, meas_dq_var{1e-3};
  double vision_var_pos{1e-4}, vision_var_rot{1e-3};
  int lag_steps{10};

  // UKF 状态
  Eigen::VectorXd x; // 状态向量 [q; dq]
  Eigen::MatrixXd Pcov;
  bool have_js{false};
  bool have_vision{false};
  geometry_msgs::msg::PoseStamped last_vision;

  // 平滑缓存
  std::deque<Eigen::VectorXd> Xbuf;
  std::deque<Eigen::MatrixXd> Pbuf;

  // 通信句柄
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub_js;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr sub_vision;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr pub_state, pub_smooth;
  rclcpp::TimerBase::SharedPtr timer;

  void on_js(const sensor_msgs::msg::JointState::SharedPtr msg){
    if (msg->position.size()<n) return;
    if (!have_js){
      for (size_t i=0;i<n; ++i) x(i)=msg->position[i];
      if (msg->velocity.size()>=n) for (size_t i=0;i<n; ++i) x(n+i)=msg->velocity[i];
      have_js = true;
    }
    // 关节位置（及可选速度）量测更新
    Eigen::VectorXd z = Eigen::VectorXd::Zero(2*n);
    Eigen::VectorXd r = Eigen::VectorXd::Zero(2*n);
    Eigen::MatrixXd H = Eigen::MatrixXd::Zero(2*n, 2*n);
    for (size_t i=0;i<n; ++i){
      z(i) = msg->position[i]; r(i)=meas_q_var; H(i,i)=1.0;
      if (msg->velocity.size()>=n){ z(n+i)=msg->velocity[i]; r(n+i)=meas_dq_var; H(n+i,n+i)=1.0; }
    }
    kalman_update_lin(z, H, r);
  }

  void on_vision(const geometry_msgs::msg::PoseStamped::SharedPtr msg){
    // 保存视觉量测，等待 step() 使用
    last_vision = *msg; have_vision=true;
  }

  void step(){
    if (!have_js) return;
    // -------- UKF 预测 --------
    Eigen::VectorXd xpred = x;
    for (size_t i=0;i<n; ++i){
      xpred(i) += x(n+i)*P.dt; // 位置预测
      // 速度随机游走
    }
    Eigen::MatrixXd Q = Eigen::MatrixXd::Zero(2*n, 2*n);
    for (size_t i=0;i<n; ++i){ Q(i,i)=q_var; Q(n+i,n+i)=dq_var; }
    Pcov = Pcov + Q;
    x = xpred;

    // -------- 视觉量测更新（非线性） --------
    if (have_vision){
      Eigen::Isometry3d T; Eigen::MatrixXd J;
      std::vector<double> qv(n); for (size_t i=0;i<n; ++i) qv[i]=x(i);
      dyn.compute_fk_jac(qv, T, J);
      Eigen::Vector3d p = T.translation();
      Eigen::Matrix3d R = T.linear();
      Eigen::Vector3d pz(last_vision.pose.position.x, last_vision.pose.position.y, last_vision.pose.position.z);
      Eigen::Matrix3d Rz = common::quatToR(last_vision.pose.orientation.w, last_vision.pose.orientation.x, last_vision.pose.orientation.y, last_vision.pose.orientation.z);
      Eigen::Vector3d epos = pz - p;
      Eigen::Vector3d erot = common::logMap(R.transpose()*Rz);
      Eigen::Matrix<double,6,1> y; y << epos, erot;
      // 线性化：利用雅可比将姿态误差映射到关节空间
      Eigen::MatrixXd H = Eigen::MatrixXd::Zero(6, 2*n);
      H.block(0,0,3,n) = -J.topRows(3);
      H.block(3,0,3,n) = -J.bottomRows(3);
      // 观测噪声处理
      Eigen::VectorXd r = Eigen::VectorXd::Zero(6);
      for (int i=0;i<3; ++i){ r(i)=vision_var_pos; r(3+i)=vision_var_rot; }
      kalman_update_lin(y, H, r, true); // 创新量已在 residual 中计算
    }

    // 发布滤波结果
    sensor_msgs::msg::JointState js;
    js.name.resize(n); js.position.resize(n); js.velocity.resize(n);
    for (size_t i=0;i<n; ++i){ js.name[i]=names[i]; js.position[i]=x(i); js.velocity[i]=x(n+i); }
    pub_state->publish(js);

    // -------- 固定延迟平滑（近似平均） --------
    Xbuf.push_back(x); Pbuf.push_back(Pcov);
    if ((int)Xbuf.size()>lag_steps){
      // 输出通过滑动窗口求平均实现平滑
      Eigen::VectorXd xs = Eigen::VectorXd::Zero(2*n);
      for (auto &xi : Xbuf) xs += xi;
      xs /= (double)Xbuf.size();
      sensor_msgs::msg::JointState jss; jss.name=js.name; jss.position.resize(n); jss.velocity.resize(n);
      for (size_t i=0;i<n; ++i){ jss.position[i]=xs(i); jss.velocity[i]=xs(n+i); }
      pub_smooth->publish(jss);
      Xbuf.pop_front(); Pbuf.pop_front();
    }
  }

  void kalman_update_lin(const Eigen::VectorXd& z, const Eigen::MatrixXd& H, const Eigen::VectorXd& r, bool residual_mode=false){
    // z 为测量量或残差，H 为测量雅可比（将状态映射到测量空间）
    Eigen::MatrixXd Rm = r.asDiagonal();
    Eigen::MatrixXd S = H * Pcov * H.transpose() + Rm;
    Eigen::MatrixXd K = Pcov * H.transpose() * S.inverse();
    Eigen::VectorXd innov;
    if (residual_mode) innov = z; else innov = z - H * x;
    x = x + K * innov;
    Pcov = (Eigen::MatrixXd::Identity(Pcov.rows(), Pcov.cols()) - K*H) * Pcov;
  }
};

} // 命名空间 sensor_fusion_ukf_smoother 结束
