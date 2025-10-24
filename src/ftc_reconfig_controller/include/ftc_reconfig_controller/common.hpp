// 作者: pj（联系: 1757853547@qq.com）
// 功能: 容错重构控制器的动力学工具与控制节点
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

// 旋量空间的叉乘矩阵
inline Eigen::Matrix3d hat(const Eigen::Vector3d& w){
  Eigen::Matrix3d W;
  W <<   0, -w(2),  w(1),
       w(2),    0, -w(0),
      -w(1), w(0),    0;
  return W;
}
// 旋量的指数映射
inline Eigen::Matrix3d expm_so3(const Eigen::Vector3d& w){
  double th = w.norm();
  if (th < 1e-9) return Eigen::Matrix3d::Identity() + hat(w);
  Eigen::Vector3d a = w / th;
  Eigen::Matrix3d A = hat(a);
  return Eigen::Matrix3d::Identity() + std::sin(th)*A + (1-std::cos(th))*(A*A);
}
// 旋量的对数映射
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
// 将 Eigen 变换转换为 Pose 消息
inline geometry_msgs::msg::Pose toPoseMsg(const Eigen::Vector3d& p, const Eigen::Matrix3d& R){
  Eigen::Quaterniond q(R);
  geometry_msgs::msg::Pose pose;
  pose.position.x = p(0); pose.position.y = p(1); pose.position.z = p(2);
  pose.orientation.x = q.x(); pose.orientation.y = q.y();
  pose.orientation.z = q.z(); pose.orientation.w = q.w();
  return pose;
}
// 计算相对位姿误差
inline Eigen::Matrix<double,6,1> poseError(const Eigen::Vector3d& p, const Eigen::Matrix3d& R,
                                           const Eigen::Vector3d& pd, const Eigen::Matrix3d& Rd){
  Eigen::Matrix<double,6,1> e;
  e.head<3>() = pd - p;
  e.tail<3>() = log_so3(R.transpose()*Rd);
  return e;
}

//KDL 动力学封装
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

namespace ftc_reconfig_controller {

struct Health {
  // 各关节健康度 [0,1]，1 表示正常，0 表示失效
  std::vector<double> joint_w;
  // 传感器状态标志
  bool js_ok{true};
  bool wrench_ok{true};
};

// 主节点：根据健康度自适应调整控制输出
class Node : public rclcpp::Node {
public:
  Node(): rclcpp::Node("ftc_reconfig_controller"){
    // 参数读取与动力学初始化
    this->declare_parameter("dt", dt);
    this->declare_parameter("base_link", base_link);
    this->declare_parameter("tip_link", tip_link);
    this->declare_parameter("Kp", std::vector<double>{150,150,150, 8,8,8});
    this->declare_parameter("Kd", std::vector<double>{25,25,25, 2.5,2.5,2.5});
    this->declare_parameter("tau_limit", std::vector<double>{50.0});
    this->declare_parameter("joint_health", std::vector<double>{1.0});
    this->declare_parameter("use_ft", use_ft);
    this->declare_parameter("ft_topic", ft_topic);
    this->declare_parameter("soften_on_contact", soften_on_contact);
    this->declare_parameter("contact_limit", contact_limit);
    this->get_parameter("dt", dt);
    this->get_parameter("base_link", base_link);
    this->get_parameter("tip_link", tip_link);
    Kp = this->get_parameter("Kp").as_double_array();
    Kd = this->get_parameter("Kd").as_double_array();
    tau_lim = this->get_parameter("tau_limit").as_double_array();
    joint_w = this->get_parameter("joint_health").as_double_array();
    this->get_parameter("use_ft", use_ft);
    this->get_parameter("ft_topic", ft_topic);
    this->get_parameter("soften_on_contact", soften_on_contact);
    this->get_parameter("contact_limit", contact_limit);

    std::string urdf_xml = this->declare_parameter("robot_description", std::string(""));
    this->get_parameter("robot_description", urdf_xml);
    if (!dyn.init_from_urdf(urdf_xml, base_link, tip_link)){
      RCLCPP_WARN(get_logger(), "KDL init failed; using identity dyn.");
    }
    n = dyn.dof()>0? dyn.dof(): 6;
    if (joint_w.empty()) joint_w = std::vector<double>(n,1.0);
    if (joint_w.size()==1) joint_w = std::vector<double>(n, joint_w[0]);
    names = dyn.joint_names(); if (names.empty()){ names.resize(n); for (size_t i=0;i<n; ++i) names[i]="joint"+std::to_string(i+1); }

    q.assign(n,0.0); dq.assign(n,0.0);
    sub_js  = this->create_subscription<sensor_msgs::msg::JointState>("/joint_states", 50, std::bind(&Node::on_js, this, std::placeholders::_1));
    sub_tar = this->create_subscription<geometry_msgs::msg::PoseStamped>("target_pose", 10, std::bind(&Node::on_target, this, std::placeholders::_1));
    if (use_ft) sub_ft = this->create_subscription<geometry_msgs::msg::WrenchStamped>(ft_topic, 10, std::bind(&Node::on_ft, this, std::placeholders::_1));
    sub_health = this->create_subscription<std_msgs::msg::Float64MultiArray>("joint_health_in", 10, std::bind(&Node::on_health, this, std::placeholders::_1));
    pub_tau = this->create_publisher<std_msgs::msg::Float64MultiArray>("torque_cmd", 10);
    pub_mode= this->create_publisher<std_msgs::msg::String>("ftc_mode", 10);
    srv_freeze = this->create_service<std_srvs::srv::Trigger>("freeze_target", [this](auto, auto res){ freeze_target(); res->success=true; res->message="frozen"; });

    // 定期计算重构控制输出
    timer = this->create_wall_timer(std::chrono::duration<double>(dt), std::bind(&Node::step, this));
    RCLCPP_INFO(get_logger(), "ftc_reconfig_controller ready. dof=%zu", n);
  }

private:
  common::Dyn dyn; size_t n{6};
  double dt{0.005};
  std::string base_link{"base_link"}, tip_link{"tool0"};
  std::vector<std::string> names;
  std::vector<double> q,dq;
  std::vector<double> Kp, Kd, tau_lim;
  std::vector<double> joint_w; // 关节健康度权重，取值范围 [0,1]
  bool use_ft{false}; std::string ft_topic{"/ft_sensor"};
  bool soften_on_contact{true}; double contact_limit{35.0};

  geometry_msgs::msg::PoseStamped target; bool have_target{false};

  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub_js;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr sub_tar;
  rclcpp::Subscription<geometry_msgs::msg::WrenchStamped>::SharedPtr sub_ft;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr sub_health;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr pub_tau;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_mode;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_freeze;
  rclcpp::TimerBase::SharedPtr timer;

  Eigen::Matrix<double,6,1> ft_meas = Eigen::Matrix<double,6,1>::Zero();
  bool have_ft{false};

  void on_js(const sensor_msgs::msg::JointState::SharedPtr msg){
    // 更新关节状态，若尚无目标则锁定当前姿态
    if (msg->position.size()<n) return;
    for (size_t i=0;i<n; ++i){
      q[i]=msg->position[i];
      if (i<msg->velocity.size()) dq[i]=msg->velocity[i];
    }
    if (!have_target) freeze_target();
  }
  void on_target(const geometry_msgs::msg::PoseStamped::SharedPtr msg){ target=*msg; have_target=true; }
  void on_ft(const geometry_msgs::msg::WrenchStamped::SharedPtr msg){
    // 记录外部力测量，用于接触检测
    ft_meas << msg->wrench.force.x, msg->wrench.force.y, msg->wrench.force.z,
               msg->wrench.torque.x, msg->wrench.torque.y, msg->wrench.torque.z;
    have_ft=true;
  }
  void on_health(const std_msgs::msg::Float64MultiArray::SharedPtr msg){
    // 更新健康度权重，默认范围裁剪到 [0,1]
    if (msg->data.empty()) return;
    if (msg->data.size()==n) joint_w = msg->data;
    else if (msg->data.size()==1) joint_w = std::vector<double>(n, msg->data[0]);
    for (auto& w: joint_w){ w = std::min(1.0, std::max(0.0, w)); }
  }
  void freeze_target(){
    // 将当前末端姿态设为新的跟踪目标
    Eigen::Vector3d p; Eigen::Matrix3d R; Eigen::MatrixXd J;
    dyn.compute_fk_jac(q, p, R, J);
    geometry_msgs::msg::PoseStamped pose; pose.header.frame_id="base"; pose.pose = common::toPoseMsg(p,R);
    target=pose; have_target=true;
  }

  void step(){
    // 根据健康度与外部力实时调整关节力矩
    Eigen::Vector3d p; Eigen::Matrix3d R; Eigen::MatrixXd J;
    dyn.compute_fk_jac(q, p, R, J);
    Eigen::Vector3d pd(target.pose.position.x, target.pose.position.y, target.pose.position.z);
    Eigen::Matrix3d Rd = Eigen::Quaterniond(target.pose.orientation.w, target.pose.orientation.x, target.pose.orientation.y, target.pose.orientation.z).normalized().toRotationMatrix();
    Eigen::Matrix<double,6,1> e = common::poseError(p,R,pd,Rd);
    Eigen::VectorXd dqv = Eigen::Map<const Eigen::VectorXd>(dq.data(), n);
    Eigen::VectorXd twist = J * dqv;

    Eigen::Matrix<double,6,1> Kp6; for (int i=0;i<6; ++i) Kp6(i) = (i<(int)Kp.size()? Kp[i]:Kp.back());
    Eigen::Matrix<double,6,1> Kd6; for (int i=0;i<6; ++i) Kd6(i) = (i<(int)Kd.size()? Kd[i]:Kd.back());
    Eigen::Matrix<double,6,1> F = Kp6.asDiagonal()*e - Kd6.asDiagonal()*twist;

    // 根据力传感器柔化末端力指令
    if (use_ft && have_ft){
      double fmag = ft_meas.head<3>().norm();
      if (soften_on_contact && fmag>0.5*contact_limit){
        double s = std::min(1.0, (fmag-0.5*contact_limit)/(0.5*contact_limit));
        F.head<3>() *= (1.0 - 0.7*s);
      }
    }

    // 采用带权最小二乘分配力矩，提升失效关节的容错性
    Eigen::VectorXd w = Eigen::VectorXd::Ones(n);
    for (size_t i=0;i<n; ++i) w(i) = std::max(1e-3, joint_w[i]); // 健康度权重
    Eigen::MatrixXd Wm = w.asDiagonal();
    Eigen::MatrixXd JW = J.transpose(); // 将末端力映射为关节力矩
    // 权重重分配：优先使用健康关节，对不健康关节增加惩罚
    Eigen::MatrixXd H = (JW.transpose() * (Wm.inverse().transpose()*Wm.inverse()) * JW);
    Eigen::VectorXd rhs = JW.transpose() * F;
    // 添加正则项增强数值稳定性
    H += 1e-6 * Eigen::MatrixXd::Identity(H.rows(), H.cols());
    Eigen::VectorXd y = H.ldlt().solve(rhs);
    Eigen::VectorXd tau = JW * y;

    // 力矩限幅：健康度越低，可用扭矩越小
    for (size_t i=0;i<n; ++i){
      double lim = tau_lim.size()==1? tau_lim[0] : tau_lim[std::min(i,tau_lim.size()-1)];
      tau(i) = std::clamp(tau(i), -lim*joint_w[i], lim*joint_w[i]); // 失效关节附近扭矩趋近于零
    }

    std_msgs::msg::Float64MultiArray out; out.data.resize(n);
    for (size_t i=0;i<n; ++i) out.data[i]=tau(i);
    pub_tau->publish(out);

    std_msgs::msg::String mode;
    bool degraded=false; for (auto& ww: joint_w) if (ww<0.99) { degraded=true; break; }
    mode.data = degraded? "DEGRADED" : "NOMINAL";
    pub_mode->publish(mode);
  }
};

} // 命名空间 ftc_reconfig_controller 结束
