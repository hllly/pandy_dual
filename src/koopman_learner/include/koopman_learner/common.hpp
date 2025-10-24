// 作者: hll（联系: 1757853547@qq.com）
// 功能: Koopman 学习节点的公共工具与模型估计逻辑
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

// KDL 动力学接口（用于获取自由度和雅可比）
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


namespace koopman_learner {

using common::Dyn; using common::Params;

// 通过在线数据驱动拟合 Koopman 线性模型的节点
class Node : public rclcpp::Node {
public:
  Node(): rclcpp::Node("koopman_learner"){
    this->declare_parameter("dt", P.dt);
    this->declare_parameter("state_topic", P.state_topic);
    this->declare_parameter("use_control", use_control);
    this->declare_parameter("lambda_reg", lambda_reg);
    this->declare_parameter("window", window);
    this->declare_parameter("base_link", base_link);
    this->declare_parameter("tip_link", tip_link);
    this->get_parameter("dt", P.dt);
    this->get_parameter("state_topic", P.state_topic);
    this->get_parameter("use_control", use_control);
    this->get_parameter("lambda_reg", lambda_reg);
    this->get_parameter("window", window);
    this->get_parameter("base_link", base_link);
    this->get_parameter("tip_link", tip_link);
    std::string urdf_xml = this->declare_parameter("robot_description", std::string(""));
    this->get_parameter("robot_description", urdf_xml);
    if (!dyn.init_from_urdf(urdf_xml, base_link, tip_link)){
      RCLCPP_WARN(get_logger(), "KDL optional here; only for dimension reference.");
    }
    n = dyn.dof()>0? dyn.dof(): 6;
    names = dyn.joint_names(); if (names.empty()){ names.resize(n); for (size_t i=0;i<n; ++i) names[i]="joint"+std::to_string(i+1); }
    // 更新维度信息
    q.assign(n,0.0); dq.assign(n,0.0); tau.assign(n,0.0);
    // 建立输入输出接口
    sub_js = this->create_subscription<sensor_msgs::msg::JointState>(P.state_topic, 50, std::bind(&Node::on_js, this, std::placeholders::_1));
    sub_tau = this->create_subscription<std_msgs::msg::Float64MultiArray>("tau_in", 10, std::bind(&Node::on_tau, this, std::placeholders::_1));
    pub_pred = this->create_publisher<std_msgs::msg::Float64MultiArray>("predict", 10);
    srv_save = this->create_service<std_srvs::srv::Trigger>("save_yaml", [this](auto, auto res){ save(); res->success=true; res->message="saved"; });
    timer = this->create_wall_timer(std::chrono::duration<double>(P.dt), std::bind(&Node::step, this));
    RCLCPP_INFO(get_logger(), "Koopman learner ready. dof=%zu", n);
  }

private:
  common::Params P;
  Dyn dyn;
  size_t n{6};
  std::vector<std::string> names;
  std::string base_link{"base_link"}, tip_link{"tool0"};
  bool use_control{true};
  double lambda_reg{1e-6};
  int window{200};

  std::vector<double> q,dq,tau;
  std::deque<Eigen::VectorXd> Xbuf, Ubuf;

  // 学习得到的 Koopman 矩阵
  Eigen::MatrixXd A, B, C; // z_{k+1}≈A z_k + B u_k，x ≈ C z
  bool have_model{false};
  int zdim{0};

  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub_js;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr sub_tau;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr pub_pred;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_save;
  rclcpp::TimerBase::SharedPtr timer;

  Eigen::VectorXd lift(const Eigen::VectorXd& x){
    // 状态向量 x = [q; dq]，维度为 2n
    Eigen::VectorXd z(4*n + 2*n); // [q; dq; q⊙q; dq⊙dq; sin(q); cos(q)]
    z.setZero();
    z.segment(0,n) = x.segment(0,n);
    z.segment(n,n) = x.segment(n,n);
    z.segment(2*n, n) = x.segment(0,n).array().square().matrix();
    z.segment(3*n, n) = x.segment(n,n).array().square().matrix();
    for (size_t i=0;i<n; ++i){
      z(4*n + i) = std::sin(x(i));
      z(5*n + i) = std::cos(x(i));
    }
    return z;
  }

  void on_tau(const std_msgs::msg::Float64MultiArray::SharedPtr msg){
    // 记录外部力矩输入，作为学习时的控制量
    if (msg->data.size()==n) tau = msg->data;
  }

  void on_js(const sensor_msgs::msg::JointState::SharedPtr msg){
    // 收集状态用于 lift，并更新速度缓存
    if (msg->position.size()<n) return;
    for (size_t i=0;i<n; ++i){
      q[i]=msg->position[i];
      dq[i]=(i<msg->velocity.size()? msg->velocity[i] : dq[i]);
    }
  }

  void train(){
    // 使用滑动窗口数据拟合 Koopman 矩阵
    if ((int)Xbuf.size()<window) return;
    int T = window-1;
    int xdim = 2*n;
    // 构造 X = [z0..z_{T-1}]、Y = [z1..z_T]、U = [u0..u_{T-1}]
    Eigen::MatrixXd Xz(zdim, T), Yz(zdim, T);
    Eigen::MatrixXd Umat = Eigen::MatrixXd::Zero(n, T);
    for (int k=0;k<T; ++k){
      Xz.col(k) = Xbuf[k];
      Yz.col(k) = Xbuf[k+1];
      if (use_control) Umat.col(k) = Ubuf[k].head(n); // 将扭矩 τ 视作控制输入
    }
    // 求解 [A B] = Y [X; U]^T ( [X; U][X; U]^T + λI )^{-1}
    Eigen::MatrixXd Z = Xz;
    Eigen::MatrixXd W = Xz * Xz.transpose();
    if (use_control){
      Z.conservativeResize(zdim + n, T);
      Z.block(zdim,0,n,T) = Umat;
      Eigen::MatrixXd XU = Z;
      Eigen::MatrixXd G = XU * XU.transpose() + lambda_reg * Eigen::MatrixXd::Identity(zdim+n, zdim+n);
      Eigen::MatrixXd H = Yz * XU.transpose();
      Eigen::MatrixXd AB = H * G.inverse();
      A = AB.leftCols(zdim);
      B = AB.rightCols(n);
    } else {
      Eigen::MatrixXd G = Xz * Xz.transpose() + lambda_reg * Eigen::MatrixXd::Identity(zdim, zdim);
      A = (Yz * Xz.transpose()) * G.inverse();
      B = Eigen::MatrixXd::Zero(zdim, n);
    }
    // 拟合输出矩阵 C（最小二乘映射 z→x）
    Eigen::MatrixXd Xmat(2*n, T);
    for (int k=0;k<T; ++k){
      Xmat.col(k) = unlift(Xbuf[k]); // 利用缓存恢复近似状态 x
    }
    Eigen::MatrixXd Gc = Xz * Xz.transpose() + lambda_reg * Eigen::MatrixXd::Identity(zdim, zdim);
    C = (Xmat * Xz.transpose()) * Gc.inverse();
    have_model=true;
  }

  Eigen::VectorXd unlift(const Eigen::VectorXd& z){
    // 由于升维时已预设顺序，可直接取前 2n 个分量作为原始状态 x
    Eigen::VectorXd x(2*n);
    x.segment(0,n) = z.segment(0,n);
    x.segment(n,n) = z.segment(n,n);
    return x;
  }

  void step(){
    // 推进数据缓冲区，并周期性更新 Koopman 模型
    Eigen::VectorXd xcur(2*n);
    for (size_t i=0;i<n; ++i){ xcur(i)=q[i]; xcur(n+i)=dq[i]; }
    if (zdim==0){ zdim = 6*n; } // 与 lift() 中的定义保持一致
    Eigen::VectorXd z = lift(xcur);
    Xbuf.push_back(z);
    if (use_control){
      Eigen::VectorXd u(n); for (size_t i=0;i<n; ++i) u(i)=tau[i];
      Ubuf.push_back(u);
    } else {
      Ubuf.push_back(Eigen::VectorXd::Zero(n));
    }
    if ((int)Xbuf.size()>window){ Xbuf.pop_front(); Ubuf.pop_front(); }

    // 定期重新训练模型
    static int cnt=0; cnt++;
    if (cnt % 50 == 0) train();

    // 根据当前模型推算下一时刻状态并发布
    if (have_model && Xbuf.size()>=1){
      Eigen::VectorXd zhat = A * Xbuf.back();
      if (use_control) zhat += B * Ubuf.back();
      Eigen::VectorXd xhat = C * zhat;
      std_msgs::msg::Float64MultiArray msg;
      msg.data.resize(2*n);
      for (size_t i=0;i<n; ++i){ msg.data[i]=xhat(i); msg.data[n+i]=xhat(n+i); }
      pub_pred->publish(msg);
    }
  }

  void save(){
    // 将当前模型矩阵保存到 YAML 文件
    std::ofstream f("/tmp/koopman_model.yaml");
    f << "zdim: " << zdim << "\n";
    auto dump=[&](const char* name, const Eigen::MatrixXd& M){
      f << name << ":\n";
      for (int i=0;i<M.rows(); ++i){
        f << "  - [";
        for (int j=0;j<M.cols(); ++j){
          f << M(i,j); if (j+1<M.cols()) f << ", ";
        }
        f << "]\n";
      }
    };
    dump("A", A); dump("B", B); dump("C", C);
    f.close();
  }
};

} // 命名空间 koopman_learner 结束
