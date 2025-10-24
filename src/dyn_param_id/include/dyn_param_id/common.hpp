// 作者: hll（联系: 1757853547@qq.com）
// 功能: 动力学参数辨识公共模块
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
  bool use_joint_effort{true}; // 若 joint_states 中提供力矩则直接使用
  std::string torque_topic{""}; // 可选的 Float64MultiArray 力矩话题
  std::vector<double> viscous;      // 粘性阻尼系数（Nm·s/rad）
  std::vector<double> torque_limit; // 力矩上限（Nm）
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


namespace dyn_param_id {

using common::Dyn; using common::Params; using common::logMap; using common::quatToR;

class Node : public rclcpp::Node {
public:
  Node(): rclcpp::Node("dyn_param_id"){
    // 读取节点参数
    this->declare_parameter("dt", P.dt);
    this->declare_parameter("state_topic", P.state_topic);
    this->declare_parameter("use_joint_effort", P.use_joint_effort);
    this->declare_parameter("torque_topic", P.torque_topic);
    this->declare_parameter("base_link", base_link);
    this->declare_parameter("tip_link", tip_link);
    this->declare_parameter("forgetting", forgetting);
    this->declare_parameter("P0", P0);
    this->declare_parameter("enable_coulomb", enable_coulomb);
    this->declare_parameter("save_path", save_path);
    this->get_parameter("dt", P.dt);
    this->get_parameter("state_topic", P.state_topic);
    this->get_parameter("use_joint_effort", P.use_joint_effort);
    this->get_parameter("torque_topic", P.torque_topic);
    this->get_parameter("base_link", base_link);
    this->get_parameter("tip_link", tip_link);
    this->get_parameter("forgetting", forgetting);
    this->get_parameter("P0", P0);
    this->get_parameter("enable_coulomb", enable_coulomb);
    this->get_parameter("save_path", save_path);
    std::string urdf_xml = this->declare_parameter("robot_description", std::string(""));
    this->get_parameter("robot_description", urdf_xml);
    if (!dyn.init_from_urdf(urdf_xml, base_link, tip_link)){
      RCLCPP_WARN(get_logger(), "KDL init failed; using identity dynamics for C/G=0.");
    }
    n = dyn.dof()>0? dyn.dof(): 6;
    names = dyn.joint_names(); if (names.empty()){ names.resize(n); for (size_t i=0;i<n; ++i) names[i]="joint"+std::to_string(i+1); }
    // 初始化递推最小二乘
    theta = Eigen::MatrixXd::Zero(n, 4);
    Pmat.resize(n); for (size_t i=0;i<n; ++i){ Pmat[i] = Eigen::Matrix4d::Identity()*P0; }
    q.assign(n,0.0); dq.assign(n,0.0); ddq.assign(n,0.0); tau.assign(n,0.0);
    // 设置通信接口
    sub_js = this->create_subscription<sensor_msgs::msg::JointState>(P.state_topic, 50, std::bind(&Node::on_js, this, std::placeholders::_1));
    if (!P.torque_topic.empty()){
      sub_tau = this->create_subscription<std_msgs::msg::Float64MultiArray>(P.torque_topic, 10, std::bind(&Node::on_tau, this, std::placeholders::_1));
    }
    pub_ff = this->create_publisher<std_msgs::msg::Float64MultiArray>("ff_torque", 10);
    pub_id = this->create_publisher<std_msgs::msg::Float64MultiArray>("identified", 10);
    srv_reset = this->create_service<std_srvs::srv::Trigger>("reset", [this](auto, auto res){ reset(); res->success=true; res->message="reset"; });
    srv_freeze= this->create_service<std_srvs::srv::Trigger>("freeze", [this](auto, auto res){ frozen=!frozen; res->success=true; res->message= frozen? "frozen":"unfrozen"; });
    srv_save  = this->create_service<std_srvs::srv::Trigger>("save_yaml", [this](auto, auto res){ save(); res->success=true; res->message="saved"; });
    timer = this->create_wall_timer(std::chrono::duration<double>(P.dt), std::bind(&Node::step, this));
    RCLCPP_INFO(get_logger(), "dyn_param_id ready. dof=%zu", n);
  }

private:
  common::Params P;
  Dyn dyn;
  size_t n{6};
  std::vector<std::string> names;
  std::string base_link{"base_link"}, tip_link{"tool0"};
  double forgetting{0.995}, P0{1e4};
  bool enable_coulomb{true};
  bool frozen{false};
  std::string save_path{"/tmp/dyn_id.yaml"};

  std::vector<double> q,dq,ddq,tau; std::vector<double> dq_prev;
  Eigen::MatrixXd theta; // 参数矩阵（n 行 4 列）
  std::vector<Eigen::Matrix4d> Pmat;
  // 通信句柄
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub_js;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr sub_tau;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr pub_ff, pub_id;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_reset, srv_freeze, srv_save;
  rclcpp::TimerBase::SharedPtr timer;

  void reset(){
    theta.setZero(); for (auto& Pi: Pmat) Pi = Eigen::Matrix4d::Identity()*P0;
  }
  void save(){
    std::ofstream f(save_path);
    f << "dof: " << n << "\nparams:\n";
    for (size_t i=0;i<n; ++i){
      f << "  - name: " << names[i] << "\n";
      f << "    J_eff: " << theta(i,0) << "\n";
      f << "    Bv: " << theta(i,1) << "\n";
      f << "    Bc: " << theta(i,2) << "\n";
      f << "    b0: " << theta(i,3) << "\n";
    }
    f.close();
  }

  void on_tau(const std_msgs::msg::Float64MultiArray::SharedPtr msg){
    if (msg->data.size()==n) tau = msg->data;
  }

  void on_js(const sensor_msgs::msg::JointState::SharedPtr msg){
    // 根据名称映射关节数据
    if (msg->position.size()<n) return;
    if (dq_prev.size()!=n) dq_prev.assign(n,0.0);
    for (size_t i=0;i<n; ++i){
      q[i]  = msg->position[i];
      if (i<msg->velocity.size()) dq[i]=msg->velocity[i];
      else dq[i] = (q[i]-q[i]) / std::max(1e-9, P.dt);
      if (P.use_joint_effort && i<msg->effort.size()) tau[i]=msg->effort[i];
    }
    for (size_t i=0;i<n; ++i){
      ddq[i] = (dq[i] - dq_prev[i]) / std::max(1e-9, P.dt);
      dq_prev[i] = dq[i];
    }
  }

  void step(){
    // 参数辨识更新
    Eigen::MatrixXd M; Eigen::VectorXd C, G;
    dyn.compute_dyn(q, dq, M, C, G);
    // 去除科氏力与重力后的剩余力矩
    for (size_t i=0;i<n; ++i){
      double y = tau[i] - C(i) - G(i);
      Eigen::Vector4d phi;
      phi << ddq[i], dq[i], (enable_coulomb? ((dq[i]>0)-(dq[i]<0)) : 0.0), 1.0;
      if (!frozen){
        Eigen::Vector4d K = (Pmat[i]*phi) / (forgetting + phi.transpose()*Pmat[i]*phi);
        double err = y - phi.transpose()*theta.row(i).transpose();
        theta.row(i) = theta.row(i) + (K*err).transpose();
        Pmat[i] = (Eigen::Matrix4d::Identity() - K*phi.transpose())*Pmat[i] / forgetting;
      }
    }
    // 发布前馈力矩
    std_msgs::msg::Float64MultiArray ff;
    ff.data.resize(n);
    for (size_t i=0;i<n; ++i){
      double J = theta(i,0), Bv = theta(i,1), Bc = theta(i,2), b0=theta(i,3);
      double s = (dq[i]>0)-(dq[i]<0);
      ff.data[i] = J*ddq[i] + Bv*dq[i] + (enable_coulomb? Bc*s:0.0) + b0 + C(i) + G(i);
    }
    pub_ff->publish(ff);
    // 发布辨识结果
    std_msgs::msg::Float64MultiArray id;
    id.data.reserve(n*4);
    for (size_t i=0;i<n; ++i){
      id.data.push_back(theta(i,0)); id.data.push_back(theta(i,1)); id.data.push_back(theta(i,2)); id.data.push_back(theta(i,3));
    }
    pub_id->publish(id);
  }
};

} // 命名空间 dyn_param_id 结束
