// 作者: pj（联系: 1757853547@qq.com）
// 功能: 混合位置/力控制器基础节点与动力学工具
#pragma once
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/wrench_stamped.hpp>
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

namespace cc {

struct Params {
  double dt{0.005};
  std::vector<double> viscous;      // 粘性摩擦系数 Nm·s/rad
  std::vector<double> torque_limit; // 扭矩限制 Nm
  bool gravity_comp{true};
};

inline Eigen::Matrix3d quatToR(double w,double x,double y,double z){
  Eigen::Quaterniond q(w,x,y,z);
  return q.normalized().toRotationMatrix();
}

inline Eigen::Vector3d logMap(const Eigen::Matrix3d& R){
  Eigen::AngleAxisd aa(R);
  return aa.axis() * aa.angle();
}

//KDL 动力学封装，提供前向运动学与雅可比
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
      // 回退策略：姿态与雅可比均设为单位
      T.setIdentity();
      J = Eigen::MatrixXd::Zero(6, n);
      J.bottomRows(n) = Eigen::MatrixXd::Identity(n,n).topRows(6);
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

struct Targets {
  // 目标位姿/速度与力（笛卡尔）
  Eigen::Vector3d p_d{0,0,0.5};
  Eigen::Matrix3d R_d{Eigen::Matrix3d::Identity()};
  Eigen::Vector3d xd_d{Eigen::Vector3d::Zero()};
  Eigen::Vector3d wd_d{Eigen::Vector3d::Zero()};
  Eigen::Vector3d F_d{Eigen::Vector3d::Zero()};
  Eigen::Vector3d M_d{Eigen::Vector3d::Zero()};
  bool have_pose{false}, have_force{false};
};

class BaseNode : public rclcpp::Node {
public:
  BaseNode(const std::string& name) : rclcpp::Node(name) {}

protected:
  Params P;
  std::string base_link{"base_link"}, tip_link{"tool0"};
  std::string state_topic{"/joint_states"}, ft_topic{"/ft_sensor"};
  std::string torque_topic{"torque_cmd"};

  Dyn dyn;
  std::vector<std::string> order;
  std::vector<double> q, dq;
  Targets tgt;
  bool have_state{false}, estop{false};

  // 通信句柄集合
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub_js;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr sub_pose;
  rclcpp::Subscription<geometry_msgs::msg::WrenchStamped>::SharedPtr sub_ft;
  rclcpp::Subscription<geometry_msgs::msg::WrenchStamped>::SharedPtr sub_target_wrench;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr pub_tau;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_estop, srv_hold;
  rclcpp::TimerBase::SharedPtr timer;

  // 最新测得的末端力
  Eigen::Vector3d Fm{Eigen::Vector3d::Zero()}, Mm{Eigen::Vector3d::Zero()};

  void init_common(const std::string& banner){
    this->declare_parameter("robot_description", std::string(""));
    this->declare_parameter("base_link", base_link);
    this->declare_parameter("tip_link", tip_link);
    this->declare_parameter("state_topic", state_topic);
    this->declare_parameter("ft_topic", ft_topic);
    this->declare_parameter("torque_topic", torque_topic);
    this->declare_parameter("dt", P.dt);
    this->declare_parameter("gravity_comp", P.gravity_comp);
    this->get_parameter("base_link", base_link);
    this->get_parameter("tip_link", tip_link);
    this->get_parameter("state_topic", state_topic);
    this->get_parameter("ft_topic", ft_topic);
    this->get_parameter("torque_topic", torque_topic);
    this->get_parameter("dt", P.dt);
    this->get_parameter("gravity_comp", P.gravity_comp);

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

    // 建立节点输入输出接口
    pub_tau = this->create_publisher<std_msgs::msg::Float64MultiArray>(torque_topic, 10);
    sub_js = this->create_subscription<sensor_msgs::msg::JointState>(state_topic, 50, std::bind(&BaseNode::on_js, this, std::placeholders::_1));
    sub_pose = this->create_subscription<geometry_msgs::msg::PoseStamped>("~target_pose", 10, std::bind(&BaseNode::on_pose, this, std::placeholders::_1));
    sub_ft   = this->create_subscription<geometry_msgs::msg::WrenchStamped>(ft_topic, 10, std::bind(&BaseNode::on_ft, this, std::placeholders::_1));
    sub_target_wrench = this->create_subscription<geometry_msgs::msg::WrenchStamped>("~target_wrench", 10, std::bind(&BaseNode::on_target_wrench, this, std::placeholders::_1));
    srv_estop = this->create_service<std_srvs::srv::Trigger>("~estop", [this](auto, auto res){ estop=true; res->success=true; res->message="estop"; });
    srv_hold  = this->create_service<std_srvs::srv::Trigger>("~hold_current", [this](auto, auto res){ hold_current(); res->success=true; res->message="holding"; });

    timer = this->create_wall_timer(std::chrono::duration<double>(P.dt), std::bind(&BaseNode::loop, this));
    RCLCPP_INFO(get_logger(), "%s ready. dof=%zu dt=%.3f", banner.c_str(), order.size(), P.dt);
  }

  void hold_current(){
    // 将当前末端姿态设置为控制目标
    Eigen::Isometry3d T; Eigen::MatrixXd J;
    dyn.compute_fk_jac(q, T, J);
    tgt.p_d = T.translation();
    tgt.R_d = T.linear();
    tgt.xd_d.setZero(); tgt.wd_d.setZero();
    tgt.have_pose = true;
  }

  void on_js(const sensor_msgs::msg::JointState::SharedPtr msg){
    // 缓存关节状态，首次收到数据时会保持当前目标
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
    // 更新笛卡尔姿态目标
    tgt.p_d = Eigen::Vector3d(msg->pose.position.x, msg->pose.position.y, msg->pose.position.z);
    tgt.R_d = quatToR(msg->pose.orientation.w, msg->pose.orientation.x, msg->pose.orientation.y, msg->pose.orientation.z);
    tgt.have_pose = true;
  }

  void on_ft(const geometry_msgs::msg::WrenchStamped::SharedPtr msg){
    // 保存来自力传感器的测量
    Fm = Eigen::Vector3d(msg->wrench.force.x, msg->wrench.force.y, msg->wrench.force.z);
    Mm = Eigen::Vector3d(msg->wrench.torque.x, msg->wrench.torque.y, msg->wrench.torque.z);
  }
  void on_target_wrench(const geometry_msgs::msg::WrenchStamped::SharedPtr msg){
    // 设置期望的末端力/力矩
    tgt.F_d = Eigen::Vector3d(msg->wrench.force.x, msg->wrench.force.y, msg->wrench.force.z);
    tgt.M_d = Eigen::Vector3d(msg->wrench.torque.x, msg->wrench.torque.y, msg->wrench.torque.z);
    tgt.have_force = true;
  }

  void loop(){
    // 定时执行控制器，输出关节力矩并限幅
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

  Eigen::VectorXd EV(const std::vector<double>& v) const { return Eigen::Map<const Eigen::VectorXd>(v.data(), v.size()); }
  std::vector<double> SV(const Eigen::VectorXd& v) const { return std::vector<double>(v.data(), v.data()+v.size()); }
};

} // 命名空间 cc 结束


namespace cc {

class HybridNode : public BaseNode {
public:
  HybridNode() : BaseNode("hybrid_pos_force_controller"){
    // 选择掩码：1 表示位置通道，0 表示力通道（六维）
    Sp = declare_parameter("Sp", std::vector<int>{1,1,1, 0,0,0}); // 默认 XYZ 走位置，RPY 走力控制
    // 增益参数
    Kp = declare_parameter("Kp", std::vector<double>{200,200,200, 10,10,10});
    Kd = declare_parameter("Kd", std::vector<double>{30,30,30, 2,2,2});
    Kf = declare_parameter("Kf", std::vector<double>{1.0,1.0,1.0, 0.1,0.1,0.1}); // 力通道比例增益（原设计 PI，此处仅保留 P）
    Df = declare_parameter("Df", std::vector<double>{5,5,5, 0.5,0.5,0.5}); // 力通道速度反馈阻尼
    init_common("Hybrid Position–Force Control");
    auto pad6d=[&](std::vector<double>& v,double d){ if(v.size()==1) v=std::vector<double>(6, v[0]); if(v.size()!=6) v.resize(6, d); };
    auto pad6i=[&](std::vector<int>& v,int d){ if(v.size()==1) v=std::vector<int>(6, v[0]); if(v.size()!=6) v.resize(6, d); };
    pad6i(Sp,1); pad6d(Kp,200); pad6d(Kd,30); pad6d(Kf,1.0); pad6d(Df,5.0);
  }

  std::vector<double> compute_tau() override {
    // 计算前向运动学和雅可比
    Eigen::Isometry3d T; Eigen::MatrixXd J;
    dyn.compute_fk_jac(q, T, J);
    Eigen::Vector3d p = T.translation();
    Eigen::Matrix3d R = T.linear();
    Eigen::VectorXd twist = J * EV(dq);
    Eigen::VectorXd xd(6); xd = twist;

    // 构造姿态误差
    Eigen::Vector3d epos = (tgt.have_pose? tgt.p_d : p) - p;
    Eigen::Vector3d erot = logMap(R.transpose() * (tgt.have_pose? tgt.R_d : R));
    Eigen::VectorXd e6(6); e6 << epos, erot;
    Eigen::VectorXd Fdes(6); Fdes.setZero();
    if (tgt.have_force){
      Fdes.head(3) = tgt.F_d;
      Fdes.tail(3) = tgt.M_d;
    }

    // 构造选择矩阵
    Eigen::Matrix<double,6,6> Spos = Eigen::Matrix<double,6,6>::Zero();
    Eigen::Matrix<double,6,6> Sforce= Eigen::Matrix<double,6,6>::Zero();
    for (int i=0;i<6; ++i){ Spos(i,i) = (Sp[i]?1.0:0.0); Sforce(i,i) = (Sp[i]?0.0:1.0); }

    // 位置通道的末端力
    Eigen::VectorXd Wp = Eigen::VectorXd::Zero(6);
    for (int i=0;i<6; ++i){
      Wp(i) = Kp[i]*e6(i) - Kd[i]*xd(i);
    }
    // 力通道的末端力
    Eigen::VectorXd Fe = Fdes - (Eigen::VectorXd(6) << Fm, Mm).finished();
    Eigen::VectorXd Wf = Eigen::VectorXd::Zero(6);
    for (int i=0;i<6; ++i){
      Wf(i) = Kf[i]*Fe(i) - Df[i]*xd(i);
    }

    Eigen::VectorXd Wcmd = Spos*Wp + Sforce*Wf;

    // 关节力矩求解
    Eigen::MatrixXd M; Eigen::VectorXd C, G;
    dyn.compute_dyn(q, dq, M, C, G);
    Eigen::VectorXd tau = J.transpose()*Wcmd;
    if (P.gravity_comp) tau += G;
    tau += EV(P.viscous).cwiseProduct(EV(dq));
    return SV(tau);
  }

private:
  std::vector<int> Sp;
  std::vector<double> Kp, Kd, Kf, Df;
};

class ControllerNode : public HybridNode {
public: ControllerNode() : HybridNode() {}
};

} // 命名空间 cc 结束
