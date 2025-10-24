// 作者: pj（联系: 1757853547@qq.com）
// 功能: CBF 速度/加速度安全过滤器的通用工具与节点实现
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

// so(3) 叉乘矩阵
inline Eigen::Matrix3d hat(const Eigen::Vector3d& w){
  Eigen::Matrix3d W;
  W <<   0, -w(2),  w(1),
       w(2),    0, -w(0),
      -w(1), w(0),    0;
  return W;
}
// so(3) 指数映射
inline Eigen::Matrix3d expm_so3(const Eigen::Vector3d& w){
  double th = w.norm();
  if (th < 1e-9) return Eigen::Matrix3d::Identity() + hat(w);
  Eigen::Vector3d a = w / th;
  Eigen::Matrix3d A = hat(a);
  return Eigen::Matrix3d::Identity() + std::sin(th)*A + (1-std::cos(th))*(A*A);
}
// so(3) 对数映射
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
// Eigen 转 Pose 消息
inline geometry_msgs::msg::Pose toPoseMsg(const Eigen::Vector3d& p, const Eigen::Matrix3d& R){
  Eigen::Quaterniond q(R);
  geometry_msgs::msg::Pose pose;
  pose.position.x = p(0); pose.position.y = p(1); pose.position.z = p(2);
  pose.orientation.x = q.x(); pose.orientation.y = q.y();
  pose.orientation.z = q.z(); pose.orientation.w = q.w();
  return pose;
}
// 计算位姿误差，前 3 维位置差，后 3 维角速度矢量
inline Eigen::Matrix<double,6,1> poseError(const Eigen::Vector3d& p, const Eigen::Matrix3d& R,
                                           const Eigen::Vector3d& pd, const Eigen::Matrix3d& Rd){
  Eigen::Matrix<double,6,1> e;
  e.head<3>() = pd - p;
  e.tail<3>() = log_so3(R.transpose()*Rd);
  return e;
}

// 简易 KDL 动力学封装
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

namespace cbf_safety_filter {

struct Obstacle { double x,y,z,r; };

// CBF 节点：根据障碍物与关节限幅过滤加速度
class Node : public rclcpp::Node {
public:
  Node(): rclcpp::Node("cbf_safety_filter"){
    // 读取相关参数并初始化障碍物/限幅配置
    this->declare_parameter("dt", dt);
    this->declare_parameter("base_link", base_link);
    this->declare_parameter("tip_link", tip_link);
    this->declare_parameter("gamma0", gamma0);
    this->declare_parameter("gamma1", gamma1);
    this->declare_parameter("margin", margin);
    this->declare_parameter("qmin", std::vector<double>{});
    this->declare_parameter("qmax", std::vector<double>{});
    this->declare_parameter("dqmax", std::vector<double>{});
    this->declare_parameter("qdd_min", std::vector<double>{});
    this->declare_parameter("qdd_max", std::vector<double>{});
    this->declare_parameter("reg", reg);
    this->declare_parameter("iters", iters);
    this->declare_parameter("step", step);
    this->declare_parameter("publish_tau", publish_tau);
    this->declare_parameter("obstacles", std::vector<double>{}); // [x,y,z,r]...
    this->get_parameter("dt", dt);
    this->get_parameter("base_link", base_link);
    this->get_parameter("tip_link", tip_link);
    this->get_parameter("gamma0", gamma0);
    this->get_parameter("gamma1", gamma1);
    this->get_parameter("margin", margin);
    qmin = this->get_parameter("qmin").as_double_array();
    qmax = this->get_parameter("qmax").as_double_array();
    dqmax= this->get_parameter("dqmax").as_double_array();
    qdd_min = this->get_parameter("qdd_min").as_double_array();
    qdd_max = this->get_parameter("qdd_max").as_double_array();
    this->get_parameter("reg", reg);
    this->get_parameter("iters", iters);
    this->get_parameter("step", step);
    this->get_parameter("publish_tau", publish_tau);
    // 障碍物参数：每 4+1 个数描述一个球形障碍物及作用链路
    auto flat = this->get_parameter("obstacles").as_double_array();
    for (size_t i=0; i+3<flat.size(); i+=4) obstacles.push_back({flat[i], flat[i+1], flat[i+2], flat[i+3]});

    std::string urdf_xml = this->declare_parameter("robot_description", std::string(""));
    this->get_parameter("robot_description", urdf_xml);
    if (!dyn.init_from_urdf(urdf_xml, base_link, tip_link)){
      RCLCPP_WARN(get_logger(), "KDL init failed; using identity dyn.");
    }
    n = dyn.dof()>0? dyn.dof(): 6;
    names = dyn.joint_names(); if (names.empty()){ names.resize(n); for (size_t i=0;i<n; ++i) names[i]="joint"+std::to_string(i+1); }
    auto pad=[&](std::vector<double>& v, double d){ if (v.empty()) v.resize(n,d); if (v.size()==1) v=std::vector<double>(n,v[0]); if ((int)v.size()!=n) v.resize(n, v.back()); };
    pad(qmin, -3.14); pad(qmax, 3.14); pad(dqmax, 2.0); pad(qdd_min, -10.0); pad(qdd_max, 10.0);

    q.assign(n,0.0); dq.assign(n,0.0); qdd_des.assign(n,0.0);

    sub_js = this->create_subscription<sensor_msgs::msg::JointState>("/joint_states", 50, std::bind(&Node::on_js, this, std::placeholders::_1));
    sub_qdd= this->create_subscription<std_msgs::msg::Float64MultiArray>("qdd_des", 10, std::bind(&Node::on_qdd, this, std::placeholders::_1));
    pub_qdd= this->create_publisher<std_msgs::msg::Float64MultiArray>("qdd_safe", 10);
    pub_tau= this->create_publisher<std_msgs::msg::Float64MultiArray>("tau_safe", 10);
    pub_h  = this->create_publisher<std_msgs::msg::Float64MultiArray>("barrier_values",10);
    timer = this->create_wall_timer(std::chrono::duration<double>(dt), std::bind(&Node::step, this));
    RCLCPP_INFO(get_logger(), "cbf_safety_filter ready. dof=%zu", n);
  }

private:
  common::Dyn dyn;
  size_t n{6}; double dt{0.005};
  std::string base_link{"base_link"}, tip_link{"tool0"};
  std::vector<std::string> names;

  std::vector<double> q,dq,qdd_des;
  double gamma0{10.0}, gamma1{5.0}, margin{0.02};
  std::vector<double> qmin,qmax,dqmax,qdd_min,qdd_max;
  double reg{1e-2}; int iters{80}; double step{0.05};
  bool publish_tau{true};
  std::vector<Obstacle> obstacles;

  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub_js;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr sub_qdd;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr pub_qdd, pub_tau, pub_h;
  rclcpp::TimerBase::SharedPtr timer;

  void on_js(const sensor_msgs::msg::JointState::SharedPtr msg){
    if (msg->position.size()<n) return;
    for (size_t i=0;i<n; ++i){
      q[i]=msg->position[i];
      if (i<msg->velocity.size()) dq[i]=msg->velocity[i];
    }
  }
  void on_qdd(const std_msgs::msg::Float64MultiArray::SharedPtr msg){
    if (msg->data.size()!=n){ RCLCPP_WARN(get_logger(),"qdd_des size!=dof"); return; }
    qdd_des = msg->data;
  }

  void step(){
    // 构造约束 A qdd ≥ b，并投影加速度到安全集合
    std::vector<Eigen::RowVectorXd> Arows;
    std::vector<double> brows;
    // 1) obstacles wrt tip
    if (!obstacles.empty()){
      // 末端与障碍物的 CBF：限制向障碍物方向的速度/加速度
      Eigen::Vector3d p; Eigen::Matrix3d R; Eigen::MatrixXd J;
      dyn.compute_fk_jac(q, p, R, J);
      Eigen::VectorXd dqv = Eigen::Map<const Eigen::VectorXd>(dq.data(), n);
      Eigen::Vector3d pdot = J.topRows(3) * dqv;
      for (auto& o : obstacles){
        Eigen::Vector3d c(o.x, o.y, o.z);
        Eigen::Vector3d d = p - c;
        double dist = d.norm();
        double h = dist - (o.r + margin);
        Eigen::Vector3d nvec = (dist>1e-9? d/dist : Eigen::Vector3d::UnitX());
        Eigen::RowVectorXd a = nvec.transpose() * J.topRows(3); // ∂h/∂q
        double hdot = nvec.transpose() * pdot;
        double b = -gamma1*hdot - gamma0*h;
        Arows.push_back(a); brows.push_back(b);
      }
    }
    // 2) joint pos limits as bounds on qdd
    for (size_t i=0;i<n; ++i){
      // 关节位置软限位
      double bl = -gamma1*dq[i] - gamma0*(q[i]-qmin[i]);
      double bu =  gamma1*dq[i] + gamma0*(qmax[i]-q[i]);
      Eigen::RowVectorXd ei = Eigen::RowVectorXd::Zero(n); ei(i)=1.0;
      Arows.push_back(ei); brows.push_back(bl);
      Arows.push_back(-ei); brows.push_back(-bu);
    }
    // 3) speed limit
    for (size_t i=0;i<n; ++i){
      // 速度饱和近似：限制越界方向的加速度
      double s = (dq[i]>0)-(dq[i]<0);
      if (std::abs(s)<1e-6) continue;
      Eigen::RowVectorXd ei = Eigen::RowVectorXd::Zero(n); ei(i) = -s;
      double b = -gamma0*(dqmax[i] - std::min(dqmax[i], std::abs(dq[i])));
      Arows.push_back(ei); brows.push_back(b);
    }
    // projected gradient
    Eigen::VectorXd qdd = Eigen::Map<const Eigen::VectorXd>(qdd_des.data(), n);
    qdd = qdd.cwiseMax(Eigen::Map<const Eigen::VectorXd>(qdd_min.data(), n));
    qdd = qdd.cwiseMin(Eigen::Map<const Eigen::VectorXd>(qdd_max.data(), n));

    for (int it=0; it<iters; ++it){
      // 采用投影梯度，迭代消除最严重的约束违反
      bool ok=true; int worst=-1; double min_violation=0.0;
      for (size_t k=0;k<Arows.size(); ++k){
        double val = (Arows[k]*qdd)(0) - brows[k];
        if (val < min_violation){ min_violation = val; worst = (int)k; ok=false; }
      }
      if (ok) break;
      Eigen::RowVectorXd a = Arows[worst];
      Eigen::VectorXd grad = a.transpose();
      qdd += step * grad;
      // 拉回到期望加速度附近，保持数值稳定
      qdd = (1.0 - reg) * qdd + reg * Eigen::Map<const Eigen::VectorXd>(qdd_des.data(), n);
      // 再次施加盒约束
      qdd = qdd.cwiseMax(Eigen::Map<const Eigen::VectorXd>(qdd_min.data(), n));
      qdd = qdd.cwiseMin(Eigen::Map<const Eigen::VectorXd>(qdd_max.data(), n));
    }

    // 发布安全加速度
    std_msgs::msg::Float64MultiArray out; out.data.resize(n);
    for (size_t i=0;i<n; ++i) out.data[i]=qdd(i);
    pub_qdd->publish(out);

    if (publish_tau){
      // 可选地计算力矩输出
      Eigen::MatrixXd M; Eigen::VectorXd C, G;
      dyn.compute_dyn(q, dq, M, C, G);
      Eigen::VectorXd tau = M * qdd + C + G;
      std_msgs::msg::Float64MultiArray t; t.data.resize(n);
      for (size_t i=0;i<n; ++i) t.data[i]=tau(i);
      pub_tau->publish(t);
    }

    // 发布障碍物 CBF 函数值，方便监控
    std_msgs::msg::Float64MultiArray hmsg;
    for (auto& o : obstacles){
      Eigen::Vector3d p; Eigen::Matrix3d R; Eigen::MatrixXd J;
      dyn.compute_fk_jac(q, p, R, J);
      Eigen::Vector3d d = p - Eigen::Vector3d(o.x,o.y,o.z);
      double h = d.norm() - (o.r + margin);
      hmsg.data.push_back(h);
    }
    pub_h->publish(hmsg);
  }
};
} // 命名空间 cbf_safety_filter 结束
