// 作者: hll（联系: 1757853547@qq.com）
// 功能: 基于 LPV 的增益调度控制节点通用实现
#pragma once
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/wrench_stamped.hpp>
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

namespace lpv_gain_scheduled_controller {

struct SchedTable {
  std::vector<double> rho;                 // 分段节点
  std::vector<std::vector<double>> Kp;     // 每个 rho 对应 6 维位置增益
  std::vector<std::vector<double>> Kd;
  std::vector<std::vector<double>> Ku;     // 可选的 LQR 增益（默认沿用 PD）
};

class Node : public rclcpp::Node {
public:
  Node(): rclcpp::Node("lpv_gain_scheduled_controller"){
    // 读取控制器相关参数并加载轨迹表格
    this->declare_parameter("dt", dt);
    this->declare_parameter("base_link", base_link);
    this->declare_parameter("tip_link", tip_link);
    this->declare_parameter("rho_mode", rho_mode);
    this->declare_parameter("rho_topic", rho_topic);
    this->declare_parameter("rho_breakpoints", std::vector<double>{0.0, 1.0});
    this->declare_parameter("Kp_table", std::vector<double>{150,150,150, 10,10,10, 200,200,200, 12,12,12}); // 2x6
    this->declare_parameter("Kd_table", std::vector<double>{25,25,25, 2.5,2.5,2.5, 35,35,35, 3.5,3.5,3.5});
    this->declare_parameter("tau_limit", std::vector<double>{50.0});
    this->get_parameter("dt", dt);
    this->get_parameter("base_link", base_link);
    this->get_parameter("tip_link", tip_link);
    this->get_parameter("rho_mode", rho_mode);
    this->get_parameter("rho_topic", rho_topic);
    auto rb = this->get_parameter("rho_breakpoints").as_double_array();
    rho_bp.assign(rb.begin(), rb.end());
    auto Kp_flat = this->get_parameter("Kp_table").as_double_array();
    auto Kd_flat = this->get_parameter("Kd_table").as_double_array();
    tau_lim = this->get_parameter("tau_limit").as_double_array();

    // 解析增益调度表，按 rho 中断点拆分
    size_t rows = rho_bp.size();
    if (Kp_flat.size() != rows*6) Kp_flat = std::vector<double>(rows*6, 150.0);
    if (Kd_flat.size() != rows*6) Kd_flat = std::vector<double>(rows*6, 25.0);
    for (size_t i=0;i<rows; ++i){
      std::vector<double> rKp(6), rKd(6);
      for (int j=0;j<6; ++j){ rKp[j]=Kp_flat[i*6+j]; rKd[j]=Kd_flat[i*6+j]; }
      Kp_table.push_back(rKp); Kd_table.push_back(rKd);
    }

    std::string urdf_xml = this->declare_parameter("robot_description", std::string(""));
    this->get_parameter("robot_description", urdf_xml);
    if (!dyn.init_from_urdf(urdf_xml, base_link, tip_link)){
      RCLCPP_WARN(get_logger(), "KDL init failed; using identity dyn.");
    }
    n = dyn.dof()>0? dyn.dof(): 6;
    q.assign(n,0.0); dq.assign(n,0.0);
    // 订阅状态与目标，发布力矩指令
    sub_js  = this->create_subscription<sensor_msgs::msg::JointState>("/joint_states", 50, std::bind(&Node::on_js, this, std::placeholders::_1));
    sub_tar = this->create_subscription<geometry_msgs::msg::PoseStamped>("target_pose", 10, std::bind(&Node::on_target, this, std::placeholders::_1));
    if (rho_mode=="topic"){
      sub_rho = this->create_subscription<std_msgs::msg::Float64MultiArray>(rho_topic, 10, std::bind(&Node::on_rho, this, std::placeholders::_1));
    }
    pub_tau = this->create_publisher<std_msgs::msg::Float64MultiArray>("torque_cmd", 10);
    pub_rho = this->create_publisher<std_msgs::msg::Float64MultiArray>("rho_debug", 10);
    timer = this->create_wall_timer(std::chrono::duration<double>(dt), std::bind(&Node::step, this));
    RCLCPP_INFO(get_logger(), "lpv_gain_scheduled_controller ready (rows=%zu).", rows);
  }

private:
  common::Dyn dyn; size_t n{6}; double dt{0.005};
  std::string base_link{"base_link"}, tip_link{"tool0"};
  std::vector<double> q,dq;
  std::vector<double> rho_bp;
  std::vector<std::vector<double>> Kp_table, Kd_table;
  std::string rho_mode{"speed"}; // "speed" (||dq||), "workspace" (||p||), "topic"
  std::string rho_topic{"/rho_in"};
  std::vector<double> tau_lim;
  geometry_msgs::msg::PoseStamped target; bool have_target{false};

  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub_js;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr sub_tar;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr sub_rho;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr pub_tau, pub_rho;
  rclcpp::TimerBase::SharedPtr timer;

  double rho_val{0.0};

  void on_js(const sensor_msgs::msg::JointState::SharedPtr msg){
    // 缓存关节状态；首次收到时锁定当前末端为目标
    if (msg->position.size()<n) return;
    for (size_t i=0;i<n; ++i){
      q[i]=msg->position[i];
      if (i<msg->velocity.size()) dq[i]=msg->velocity[i];
    }
    if (!have_target) freeze_target();
  }
  void on_target(const geometry_msgs::msg::PoseStamped::SharedPtr msg){ target=*msg; have_target=true; }
  void on_rho(const std_msgs::msg::Float64MultiArray::SharedPtr msg){
    // 外部话题提供调度变量
    if (!msg->data.empty()) rho_val = msg->data[0];
  }
  void freeze_target(){
    Eigen::Vector3d p; Eigen::Matrix3d R; Eigen::MatrixXd J;
    dyn.compute_fk_jac(q, p, R, J);
    geometry_msgs::msg::PoseStamped pose; pose.header.frame_id="base"; pose.pose = common::toPoseMsg(p,R);
    target=pose; have_target=true;
  }

  void step(){
    // 计算调度变量 rho 并插值获取增益
    if (rho_mode=="speed"){
      double s=0.0; for (double v: dq) s += v*v; rho_val = std::sqrt(s);
    } else if (rho_mode=="workspace"){
      Eigen::Vector3d p; Eigen::Matrix3d R; Eigen::MatrixXd J;
      dyn.compute_fk_jac(q, p, R, J);
      rho_val = p.norm();
    }
    // 插值计算增益
    auto gains = interp6(Kp_table, Kd_table, rho_bp, rho_val);
    Eigen::Matrix<double,6,1> Kp6, Kd6;
    for (int i=0;i<6; ++i){ Kp6(i)=gains.first[i]; Kd6(i)=gains.second[i]; }

    // 任务空间 PD 控制律
    Eigen::Vector3d p; Eigen::Matrix3d R; Eigen::MatrixXd J;
    dyn.compute_fk_jac(q, p, R, J);
    Eigen::Vector3d pd(target.pose.position.x, target.pose.position.y, target.pose.position.z);
    Eigen::Matrix3d Rd = Eigen::Quaterniond(target.pose.orientation.w, target.pose.orientation.x, target.pose.orientation.y, target.pose.orientation.z).normalized().toRotationMatrix();
    Eigen::Matrix<double,6,1> e = common::poseError(p,R,pd,Rd);
    Eigen::VectorXd dqv = Eigen::Map<const Eigen::VectorXd>(dq.data(), n);
    Eigen::VectorXd twist = J * dqv;
    Eigen::Matrix<double,6,1> F = Kp6.asDiagonal()*e - Kd6.asDiagonal()*twist;

    Eigen::MatrixXd M; Eigen::VectorXd C,G; dyn.compute_dyn(q,dq,M,C,G);
    Eigen::VectorXd tau = J.transpose()*F + C + G;

    for (size_t i=0;i<n; ++i){
      double lim = tau_lim.size()==1? tau_lim[0] : tau_lim[std::min(i,tau_lim.size()-1)];
      tau(i) = std::clamp(tau(i), -lim, lim);
    }

    std_msgs::msg::Float64MultiArray out; out.data.resize(n);
    for (size_t i=0;i<n; ++i) out.data[i]=tau(i);
    pub_tau->publish(out);

    std_msgs::msg::Float64MultiArray rhomsg; rhomsg.data = {rho_val}; pub_rho->publish(rhomsg);
  }

  std::pair<std::array<double,6>, std::array<double,6>> interp6(const std::vector<std::vector<double>>& KpT,
                                                                const std::vector<std::vector<double>>& KdT,
                                                                const std::vector<double>& bp, double rv){
    size_t m = bp.size();
    if (m==0){ return {{150,150,150,10,10,10}, {25,25,25,2.5,2.5,2.5}}; }
    if (rv <= bp.front()){
      std::array<double,6> a,b; for (int i=0;i<6; ++i){ a[i]=KpT.front()[i]; b[i]=KdT.front()[i]; } return {a,b};
    }
    if (rv >= bp.back()){
      std::array<double,6> a,b; for (int i=0;i<6; ++i){ a[i]=KpT.back()[i]; b[i]=KdT.back()[i]; } return {a,b};
    }
    size_t idx=0;
    for (size_t i=0;i<m-1; ++i){ if (rv>=bp[i] && rv<=bp[i+1]){ idx=i; break; } }
    double t = (rv - bp[idx]) / std::max(1e-9, (bp[idx+1]-bp[idx]));
    std::array<double,6> a,b;
    for (int i=0;i<6; ++i){
      a[i] = (1-t)*KpT[idx][i] + t*KpT[idx+1][i];
      b[i] = (1-t)*KdT[idx][i] + t*KdT[idx+1][i];
    }
    return {a,b};
  }
};

} // 命名空间 lpv_gain_scheduled_controller 结束
