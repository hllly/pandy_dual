// 作者: pj（联系: 1757853547@qq.com）
// 功能: 基于 GP 的残差补偿器公共工具与节点实现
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
  bool use_joint_effort{true}; // 是否直接读取 joint_states 力矩
  std::string torque_topic{""}; // 备用力矩话题
  std::vector<double> viscous;      // 粘性摩擦 Nm·s/rad
  std::vector<double> torque_limit; // 力矩限制 Nm
};

//KDL 动力学封装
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


namespace gp_residual_compensator {

using common::Dyn; using common::Params;

struct GP {
  // 每个关节使用 RBF 核的高斯过程
  int D{3}; // 特征由关节位置、速度与加速度组成
  int Nmax{512};
  double sigma_f{5.0}, ell{0.5}, sigma_n{0.5};
  std::vector<Eigen::VectorXd> X; // 特征向量序列
  Eigen::VectorXd y; // 残差观测
  Eigen::MatrixXd L; //K+σ_n^2 I 的乔列斯基分解
  bool factored{false};

  void reset(){ X.clear(); y.resize(0); L.resize(0,0); factored=false; }

  void add(const Eigen::VectorXd& x, double yi){
    X.push_back(x);
    if (y.size()==0) y = Eigen::VectorXd::Zero(1); else {
      Eigen::VectorXd ynew(y.size()+1); ynew.head(y.size())=y; ynew(y.size())=0; y=ynew;
    }
    y(y.size()-1)=yi;
    if ((int)X.size()>Nmax){
      // 移除最早的数据点，保持窗口大小
      X.erase(X.begin()); y = y.tail(y.size()-1);
    }
    factored=false;
  }

  double k(const Eigen::VectorXd& a, const Eigen::VectorXd& b) const {
    double d2 = (a-b).squaredNorm() / (ell*ell);
    return sigma_f*sigma_f * std::exp(-0.5*d2);
  }

  void factor(){
    int N=X.size(); if (N==0){ factored=false; return; }
    Eigen::MatrixXd K(N,N);
    for (int i=0;i<N; ++i){
      for (int j=0;j<N; ++j){
        K(i,j)=k(X[i],X[j]);
      }
    }
    K += (sigma_n*sigma_n) * Eigen::MatrixXd::Identity(N,N);
    Eigen::LLT<Eigen::MatrixXd> llt(K);
    L = llt.matrixL();
    factored=true;
  }

  std::pair<double,double> predict(const Eigen::VectorXd& xstar){
    int N = X.size();
    if (N==0) return {0.0, sigma_f};
    if (!factored) factor();
    Eigen::VectorXd kstar(N);
    for (int i=0;i<N; ++i) kstar(i)=k(X[i],xstar);
    // 利用乔列斯基分解求解系数向量
    Eigen::VectorXd alpha = L.transpose().triangularSolve(L.triangularSolve(y));
    double mean = kstar.dot(alpha);
    // 求解线性方程 L v = k*
    Eigen::VectorXd v = L.triangularSolve(kstar);
    double var = k(xstar,xstar) - v.dot(v);
    var = std::max(1e-9, var);
    return {mean, std::sqrt(var)};
  }
};

// 基于高斯过程的残差补偿节点：估计未建模力矩
class Node : public rclcpp::Node {
public:
  Node(): rclcpp::Node("gp_residual_compensator"){
    // 参数加载
    this->declare_parameter("dt", P.dt);
    this->declare_parameter("state_topic", P.state_topic);
    this->declare_parameter("base_link", base_link);
    this->declare_parameter("tip_link", tip_link);
    this->declare_parameter("tau_topic", tau_topic);
    this->declare_parameter("sigma_f", sigma_f);
    this->declare_parameter("ell", ell);
    this->declare_parameter("sigma_n", sigma_n);
    this->declare_parameter("max_points", Nmax);
    this->declare_parameter("train_every", train_every);
    this->declare_parameter("viscous", P.viscous);
    this->get_parameter("dt", P.dt);
    this->get_parameter("state_topic", P.state_topic);
    this->get_parameter("base_link", base_link);
    this->get_parameter("tip_link", tip_link);
    this->get_parameter("tau_topic", tau_topic);
    this->get_parameter("sigma_f", sigma_f);
    this->get_parameter("ell", ell);
    this->get_parameter("sigma_n", sigma_n);
    this->get_parameter("max_points", Nmax);
    this->get_parameter("train_every", train_every);
    this->get_parameter("viscous", P.viscous);
    std::string urdf_xml = this->declare_parameter("robot_description", std::string(""));
    this->get_parameter("robot_description", urdf_xml);
    if (!dyn.init_from_urdf(urdf_xml, base_link, tip_link)){
      RCLCPP_WARN(get_logger(), "KDL init failed; using identity dynamics (C=G=0, M=I).");
    }
    n = dyn.dof()>0? dyn.dof(): 6;
    names = dyn.joint_names(); if (names.empty()){ names.resize(n); for (size_t i=0;i<n; ++i) names[i]="joint"+std::to_string(i+1); }
    // 初始化高斯过程模型与状态缓存
    gp.resize(n); for (auto& g : gp){ g.D=3; g.Nmax=Nmax; g.sigma_f=sigma_f; g.ell=ell; g.sigma_n=sigma_n; g.reset(); }
    q.assign(n,0.0); dq.assign(n,0.0); ddq.assign(n,0.0); tau.assign(n,0.0);
    dq_prev.assign(n,0.0);
    // 设置订阅与发布接口
    sub_js = this->create_subscription<sensor_msgs::msg::JointState>(P.state_topic, 50, std::bind(&Node::on_js, this, std::placeholders::_1));
    if (!tau_topic.empty()) sub_tau = this->create_subscription<std_msgs::msg::Float64MultiArray>(tau_topic, 10, std::bind(&Node::on_tau, this, std::placeholders::_1));
    pub_comp = this->create_publisher<std_msgs::msg::Float64MultiArray>("tau_comp", 10);
    pub_unc  = this->create_publisher<std_msgs::msg::Float64MultiArray>("uncertainty", 10);
    timer = this->create_wall_timer(std::chrono::duration<double>(P.dt), std::bind(&Node::step, this));
    RCLCPP_INFO(get_logger(), "GP compensator ready. dof=%zu", n);
  }

private:
  common::Params P;
  Dyn dyn;
  size_t n{6};
  std::vector<std::string> names;
  std::string base_link{"base_link"}, tip_link{"tool0"};
  std::string tau_topic{""};
  int Nmax{512}, train_every{10}, step_count{0};
  double sigma_f{5.0}, ell{0.5}, sigma_n{0.5};
  std::vector<double> q,dq,ddq,tau,dq_prev;
  std::vector<GP> gp;

  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub_js;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr sub_tau;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr pub_comp, pub_unc;
  rclcpp::TimerBase::SharedPtr timer;

  void on_tau(const std_msgs::msg::Float64MultiArray::SharedPtr msg){
    // 外部力矩来源（若有）覆盖当前力矩估计
    if (msg->data.size()==n) tau = msg->data;
  }

  void on_js(const sensor_msgs::msg::JointState::SharedPtr msg){
    // 缓存关节状态并估计加速度，用于 GP 训练
    if (msg->position.size()<n) return;
    for (size_t i=0;i<n; ++i){
      q[i]=msg->position[i];
      dq[i]=(i<msg->velocity.size()? msg->velocity[i] : dq[i]);
      if (i<msg->effort.size()) tau[i]=msg->effort[i];
    }
    for (size_t i=0;i<n; ++i){
      ddq[i]=(dq[i]-dq_prev[i])/std::max(1e-9, P.dt);
      dq_prev[i]=dq[i];
    }
  }

  void step(){
    // 计算模型力矩并更新 GP 数据集
    Eigen::MatrixXd M; Eigen::VectorXd C, G;
    dyn.compute_dyn(q, dq, M, C, G);
    Eigen::VectorXd tau_model = M * Eigen::Map<Eigen::VectorXd>(ddq.data(), ddq.size()) + C + G +
      Eigen::Map<Eigen::VectorXd>(P.viscous.data(), P.viscous.size()).cwiseProduct(Eigen::Map<Eigen::VectorXd>(dq.data(), dq.size()));
    // 根据残差更新训练数据并视需要重新分解
    for (size_t i=0;i<n; ++i){
      double r = tau[i] - tau_model(i);
      Eigen::VectorXd xi(3); xi << q[i], dq[i], ddq[i];
      gp[i].add(xi, r);
    }
    ++step_count;
    if (step_count % train_every == 0){
      for (auto& g : gp) g.factor();
    }
    // 预测补偿力矩并输出
    std_msgs::msg::Float64MultiArray comp, unc;
    comp.data.resize(n); unc.data.resize(n);
    for (size_t i=0;i<n; ++i){
      Eigen::VectorXd xi(3); xi << q[i], dq[i], ddq[i];
      auto [m,s] = gp[i].predict(xi);
      comp.data[i]=m; unc.data[i]=s;
    }
    pub_comp->publish(comp); pub_unc->publish(unc);
  }
};

} // 命名空间 gp_residual_compensator 结束
