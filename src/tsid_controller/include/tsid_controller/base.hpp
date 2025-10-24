// 作者: pj（联系: 1757853547@qq.com）
// 功能: TSID 控制器基础节点与任务空间求解逻辑
#pragma once
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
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
#include <cmath>

namespace oscn {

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
  std::vector<double> viscous;      // 粘性摩擦 Nm·s/rad
  std::vector<double> torque_limit; // 扭矩限制 Nm
  bool gravity_comp{true};
  double pinv_damping{1e-6}; // 阻尼伪逆系数
};

struct Targets {
  Eigen::Vector3d p_d{0.4,0.0,0.3};
  Eigen::Matrix3d R_d{Eigen::Matrix3d::Identity()};
  Eigen::Vector3d xd_d{Eigen::Vector3d::Zero()};
  Eigen::Vector3d xdd_d{Eigen::Vector3d::Zero()};
  Eigen::Vector3d wd_d{Eigen::Vector3d::Zero()};
  Eigen::Vector3d wdd_d{Eigen::Vector3d::Zero()};
  bool have_pose{false};
  std::vector<double> q_posture; // 姿态（零空间）目标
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
  Targets tgt;
  bool have_state{false}, estop{false};

  // 通信句柄
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub_js;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr sub_pose;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr sub_posture;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr pub_tau;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_estop, srv_hold;
  rclcpp::TimerBase::SharedPtr timer;

  // 保存上一时刻的雅可比，用于估计 Jdot
  Eigen::MatrixXd Jprev;

  void init_common(const std::string& banner){
    this->declare_parameter("robot_description", std::string(""));
    this->declare_parameter("base_link", base_link);
    this->declare_parameter("tip_link", tip_link);
    this->declare_parameter("state_topic", state_topic);
    this->declare_parameter("torque_topic", torque_topic);
    this->declare_parameter("dt", P.dt);
    this->declare_parameter("gravity_comp", P.gravity_comp);
    this->declare_parameter("pinv_damping", P.pinv_damping);
    this->get_parameter("base_link", base_link);
    this->get_parameter("tip_link", tip_link);
    this->get_parameter("state_topic", state_topic);
    this->get_parameter("torque_topic", torque_topic);
    this->get_parameter("dt", P.dt);
    this->get_parameter("gravity_comp", P.gravity_comp);
    this->get_parameter("pinv_damping", P.pinv_damping);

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
    sub_posture = this->create_subscription<std_msgs::msg::Float64MultiArray>("~posture_target", 10, std::bind(&BaseNode::on_posture, this, std::placeholders::_1));
    srv_estop = this->create_service<std_srvs::srv::Trigger>("~estop", [this](auto, auto res){ estop=true; res->success=true; res->message="estop"; });
    srv_hold = this->create_service<std_srvs::srv::Trigger>("~hold_current", [this](auto, auto res){ hold_current(); res->success=true; res->message="holding"; });

    timer = this->create_wall_timer(std::chrono::duration<double>(P.dt), std::bind(&BaseNode::loop, this));
    RCLCPP_INFO(get_logger(), "%s ready. dof=%zu dt=%.3f", banner.c_str(), order.size(), P.dt);
  }

  void hold_current(){
    // 将当前末端姿态及关节位置作为新的参考
    Eigen::Isometry3d T; Eigen::MatrixXd J;
    dyn.compute_fk_jac(q, T, J);
    tgt.p_d = T.translation();
    tgt.R_d = T.linear();
    tgt.have_pose = true;
    tgt.q_posture = q;
  }

  void on_js(const sensor_msgs::msg::JointState::SharedPtr msg){
    // 缓存关节状态并在首次回调时冻结当前目标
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
    // 更新任务空间位姿参考
    tgt.p_d = Eigen::Vector3d(msg->pose.position.x, msg->pose.position.y, msg->pose.position.z);
    tgt.R_d = quatToR(msg->pose.orientation.w, msg->pose.orientation.x, msg->pose.orientation.y, msg->pose.orientation.z);
    tgt.have_pose = true;
  }

  void on_posture(const std_msgs::msg::Float64MultiArray::SharedPtr msg){
    // 更新零空间姿态目标
    tgt.q_posture = msg->data;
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

  // 工具函数
  Eigen::VectorXd EV(const std::vector<double>& v) const { return Eigen::Map<const Eigen::VectorXd>(v.data(), v.size()); }
  std::vector<double> SV(const Eigen::VectorXd& v) const { return std::vector<double>(v.data(), v.data()+v.size()); }

  // 阻尼伪逆（SVD）
  Eigen::MatrixXd pinv(const Eigen::MatrixXd& A, double damping) const {
    Eigen::JacobiSVD<Eigen::MatrixXd> svd(A, Eigen::ComputeThinU | Eigen::ComputeThinV);
    Eigen::VectorXd s = svd.singularValues();
    Eigen::VectorXd sinv = s;
    for (int i=0;i<s.size(); ++i){
      double si = s(i);
      sinv(i) = si / (si*si + damping);
    }
    return svd.matrixV() * sinv.asDiagonal() * svd.matrixU().transpose();
  }

};

} // 命名空间 oscn 结束


namespace oscn {

class TSIDNode : public BaseNode {
public:
  TSIDNode() : BaseNode("tsid_controller"){
    Kp = declare_parameter("Kp", std::vector<double>{200,200,200, 20,20,20});
    Kd = declare_parameter("Kd", std::vector<double>{30,30,30, 4,4,4});
    w_post = declare_parameter("w_posture", 0.1);
    kp_post = declare_parameter("kp_posture", std::vector<double>{10.0});
    kd_post = declare_parameter("kd_posture", std::vector<double>{2.0});
    init_common("Task-Space Inverse Dynamics (TSID)");
    auto pad6=[&](std::vector<double>& v,double d){ if(v.size()==1) v=std::vector<double>(6,v[0]); if(v.size()!=6) v.resize(6, d); };
    pad6(Kp,200); pad6(Kd,30);
    auto padn=[&](std::vector<double>& v,double d){ if(v.size()==1) v=std::vector<double>(order.size(),v[0]); if(v.size()!=order.size()) v.resize(order.size(), d); };
    padn(kp_post,10.0); padn(kd_post,2.0);
    if (tgt.q_posture.empty()) tgt.q_posture = std::vector<double>(order.size(), 0.0);
    Jprev = Eigen::MatrixXd::Zero(6, order.size());
  }

  std::vector<double> compute_tau() override {
    Eigen::Isometry3d T; Eigen::MatrixXd J;
    dyn.compute_fk_jac(q, T, J);
    Eigen::Vector3d p = T.translation(); Eigen::Matrix3d R = T.linear();
    Eigen::MatrixXd M; Eigen::VectorXd C, G;
    dyn.compute_dyn(q, dq, M, C, G);
    Eigen::MatrixXd Minv = M.inverse();
    // 计算任务空间运动学量
    Eigen::Vector3d pd = tgt.have_pose? tgt.p_d : p;
    Eigen::Matrix3d Rd = tgt.have_pose? tgt.R_d : R;
    Eigen::Vector3d epos = pd - p;
    Eigen::Vector3d erot = logMap(R.transpose()*Rd);
    Eigen::Matrix<double,6,1> e; e << epos, erot;
    Eigen::Matrix<double,6,1> xdd_cmd;
    // 将期望扭转设为零（静态任务）
    Eigen::VectorXd twist = J * EV(dq);
    for (int i=0;i<6; ++i) xdd_cmd(i) = Kp[i]*e(i) - Kd[i]*twist(i);

    // 使用差分估计 Jdot * dq
    Eigen::MatrixXd Jdot = (J - Jprev) / P.dt; Jprev = J;
    Eigen::VectorXd Jdotdq = Jdot * EV(dq);

    // 优先级 1：末端任务，求解 q̈ 使 J q̈ ≈ xdd_cmd + J̇ q̇
    Eigen::VectorXd b1 = xdd_cmd + Jdotdq;
    Eigen::MatrixXd A1 = J;
    Eigen::MatrixXd W1 = Eigen::MatrixXd::Identity(6,6);
    Eigen::MatrixXd A1T = A1.transpose();
    Eigen::MatrixXd qdd_task = (A1T * W1 * A1 + 1e-6*Eigen::MatrixXd::Identity(order.size(),order.size())).ldlt().solve(A1T * W1 * b1);

    // 优先级 2：在零空间内维持姿态
    Eigen::MatrixXd JMJM = J * Minv * J.transpose();
    Eigen::MatrixXd Lambda = pinv(JMJM, P.pinv_damping);
    Eigen::MatrixXd Jbar = Minv * J.transpose() * Lambda; // 动力学一致的伪逆
    Eigen::MatrixXd N = Eigen::MatrixXd::Identity(order.size(), order.size()) - Jbar * J;
    Eigen::VectorXd qdd_post = Eigen::VectorXd::Zero(order.size());
    if (!tgt.q_posture.empty()){
      Eigen::VectorXd epos_q = EV(tgt.q_posture) - EV(q);
      Eigen::VectorXd edq_q  = - EV(dq);
      Eigen::VectorXd vq = EV(kp_post).cwiseProduct(epos_q) + EV(kd_post).cwiseProduct(edq_q);
      qdd_post = N * vq;
    }

    Eigen::VectorXd qdd = qdd_task + w_post * qdd_post;

    // 逆动力学计算关节力矩
    Eigen::VectorXd tau = M * qdd + C + (P.gravity_comp? G : Eigen::VectorXd::Zero(G.size()));
    tau += EV(P.viscous).cwiseProduct(EV(dq));
    return SV(tau);
  }

private:
  std::vector<double> Kp, Kd, kp_post, kd_post;
  double w_post{0.1};
};

class ControllerNode : public TSIDNode {
public: ControllerNode() : TSIDNode() {}
};

} // 命名空间 oscn 结束
