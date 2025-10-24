// 作者: hll（联系: 1757853547@qq.com）
// 功能: 基于 BOCPD 的异常监控通用实现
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

namespace anomaly_bocpd_monitor {

// 一维 BOCPD（学生 t 预测 + 正态-逆伽马先验），运行长度截断为 Rmax
struct BOCPD {
  int Rmax{200};
  double lambda_h{200.0}; // 常数危险率（期望段长）
  // 正态-逆伽马先验超参数
  double mu0{0.0}, kappa0{1e-3}, alpha0{1.0}, beta0{1.0};

  // 内部状态
  std::vector<double> run_prob;   // 运行长度概率 P(r_t = r)
  std::vector<double> mu, kappa, alpha, beta; // 每个运行长度的后验参数

  void init(int Rmax_, double lambda_, double mu0_, double kappa0_, double alpha0_, double beta0_){
    Rmax = Rmax_; lambda_h = lambda_; mu0 = mu0_; kappa0 = kappa0_; alpha0 = alpha0_; beta0 = beta0_;
    run_prob.assign(Rmax+1, 0.0); run_prob[0]=1.0;
    mu.assign(Rmax+1, mu0); kappa.assign(Rmax+1, kappa0); alpha.assign(Rmax+1, alpha0); beta.assign(Rmax+1, beta0);
  }

  // 处理新样本 x 并返回变点概率与异常分数（1 - 预测似然）
  std::pair<double,double> step(double x){
    const double H = 1.0/lambda_h;
    std::vector<double> pred(Rmax+1, 0.0);
    // 学生 t 分布下的预测似然（积分掉均值与方差）
    for (int r=0; r<=Rmax; ++r){
      double dof = 2.0*alpha[r];
      double scale = std::sqrt( (beta[r]*(kappa[r]+1.0)) / (alpha[r]*kappa[r]) );
      double z = (x - mu[r]) / (scale + 1e-12);
      // 学生 t 概率密度（差一个常数，稍后归一化）
      pred[r] = std::pow(1.0 + (z*z)/dof, -(dof+1.0)/2.0);
      if (!std::isfinite(pred[r])) pred[r]=1e-12;
    }
    // 运行长度增长与变点分支
    std::vector<double> new_run(Rmax+1, 0.0);
    double evidence = 0.0;
    // 运行长度增长 r->r+1
    for (int r=0; r<Rmax; ++r){
      double val = run_prob[r] * pred[r] * (1.0 - H);
      new_run[r+1] += val;
      evidence += val;
    }
    // 变点：在 r=0 位置重新开始新的运行段
    double cp_val_sum = 0.0;
    for (int r=0; r<=Rmax; ++r){ cp_val_sum += run_prob[r] * pred[r] * H; }
    new_run[0] += cp_val_sum;
    evidence += cp_val_sum;
    // 对概率进行归一化
    if (evidence < 1e-30) evidence = 1e-30;
    for (int r=0; r<=Rmax; ++r) new_run[r] /= evidence;

    // 为每个运行长度更新 NIG 后验（向前平移）
    std::vector<double> mu_new(Rmax+1, mu0), kappa_new(Rmax+1, kappa0), alpha_new(Rmax+1, alpha0), beta_new(Rmax+1, beta0);
    // r=0 时重置为先验
    for (int r=1; r<=Rmax; ++r){
      double mu_r = mu[r-1], kappa_r = kappa[r-1], alpha_r = alpha[r-1], beta_r = beta[r-1];
      double kappa_up = kappa_r + 1.0;
      double mu_up = (kappa_r*mu_r + x) / kappa_up;
      double alpha_up = alpha_r + 0.5;
      double beta_up = beta_r + 0.5 * ( (x - mu_r)*(x - mu_r) * kappa_r / kappa_up );
      mu_new[r]=mu_up; kappa_new[r]=kappa_up; alpha_new[r]=alpha_up; beta_new[r]=beta_up;
    }

    run_prob.swap(new_run); mu.swap(mu_new); kappa.swap(kappa_new); alpha.swap(alpha_new); beta.swap(beta_new);
    // 变点概率即 r=0 上的概率质量
    double p_cp = run_prob[0];
    double anomaly = 1.0 - std::min(1.0, evidence); // 启发式指标
    return {p_cp, anomaly};
  }
};

class Node : public rclcpp::Node {
public:
  Node(): rclcpp::Node("anomaly_bocpd_monitor"){
    this->declare_parameter("dt", dt);
    this->declare_parameter("mode", mode);
    this->declare_parameter("residual_dim", residual_dim);
    this->declare_parameter("Rmax", Rmax);
    this->declare_parameter("lambda_h", lambda_h);
    this->declare_parameter("mu0", mu0);
    this->declare_parameter("kappa0", kappa0);
    this->declare_parameter("alpha0", alpha0);
    this->declare_parameter("beta0", beta0);
    this->get_parameter("dt", dt);
    this->get_parameter("mode", mode);
    this->get_parameter("residual_dim", residual_dim);
    this->get_parameter("Rmax", Rmax);
    this->get_parameter("lambda_h", lambda_h);
    this->get_parameter("mu0", mu0);
    this->get_parameter("kappa0", kappa0);
    this->get_parameter("alpha0", alpha0);
    this->get_parameter("beta0", beta0);

    // 残差生成相关参数
    this->declare_parameter("use_model_residual", use_model_residual);
    this->declare_parameter("base_link", base_link);
    this->declare_parameter("tip_link", tip_link);
    this->declare_parameter("tau_topic", tau_topic);
    this->get_parameter("use_model_residual", use_model_residual);
    this->get_parameter("base_link", base_link);
    this->get_parameter("tip_link", tip_link);
    this->get_parameter("tau_topic", tau_topic);

    bocpds.resize(residual_dim);
    for (int i=0;i<residual_dim; ++i) bocpds[i].init(Rmax, lambda_h, mu0, kappa0, alpha0, beta0);

    if (use_model_residual){
      std::string urdf_xml = this->declare_parameter("robot_description", std::string(""));
      this->get_parameter("robot_description", urdf_xml);
      if (!dyn.init_from_urdf(urdf_xml, base_link, tip_link)){
        RCLCPP_WARN(get_logger(), "KDL init failed; residual will use velocity predictor.");
        use_model_residual=false;
      }
    }

    sub_js = this->create_subscription<sensor_msgs::msg::JointState>("/joint_states", 50, std::bind(&Node::on_js, this, std::placeholders::_1));
    if (use_model_residual) sub_tau = this->create_subscription<std_msgs::msg::Float64MultiArray>(tau_topic, 10, std::bind(&Node::on_tau, this, std::placeholders::_1));
    if (mode=="external") sub_res = this->create_subscription<std_msgs::msg::Float64MultiArray>("residual_in", 10, std::bind(&Node::on_res, this, std::placeholders::_1));

    pub_cp  = this->create_publisher<std_msgs::msg::Float64MultiArray>("cp_prob", 10);
    pub_an  = this->create_publisher<std_msgs::msg::Float64MultiArray>("anomaly_score", 10);
    pub_res = this->create_publisher<std_msgs::msg::Float64MultiArray>("residual_out", 10);

    timer = this->create_wall_timer(std::chrono::duration<double>(dt), std::bind(&Node::step, this));
    RCLCPP_INFO(get_logger(), "anomaly_bocpd_monitor ready. dim=%d", residual_dim);
  }

private:
  double dt{0.01}; std::string mode{"model"}; int residual_dim{6};
  int Rmax{200}; double lambda_h{200.0};
  double mu0{0.0}, kappa0{1e-3}, alpha0{1.0}, beta0{1.0};
  bool use_model_residual{true};
  std::string base_link{"base_link"}, tip_link{"tool0"};
  std::string tau_topic{"torque_cmd"};

  common::Dyn dyn;
  std::vector<double> q,dq; std::vector<double> tau_in;
  std::deque<std::vector<double>> q_hist;
  std::vector<BOCPD> bocpds;

  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub_js;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr sub_tau;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr sub_res;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr pub_cp, pub_an, pub_res;
  rclcpp::TimerBase::SharedPtr timer;

  void on_js(const sensor_msgs::msg::JointState::SharedPtr msg){
    size_t n = msg->position.size();
    if (q.empty()){ q.assign(n,0.0); dq.assign(n,0.0); tau_in.assign(n,0.0); }
    for (size_t i=0;i<n; ++i){
      double qprev = q[i];
      q[i]=msg->position[i];
      if (i<msg->velocity.size()) dq[i]=msg->velocity[i]; else dq[i]=(q[i]-qprev)/std::max(1e-9, dt);
    }
    q_hist.push_back(q);
    while (q_hist.size()>3) q_hist.pop_back();
  }
  void on_tau(const std_msgs::msg::Float64MultiArray::SharedPtr msg){
    if (tau_in.size()!=msg->data.size()) tau_in.resize(msg->data.size());
    for (size_t i=0;i<msg->data.size(); ++i) tau_in[i]=msg->data[i];
  }
  void on_res(const std_msgs::msg::Float64MultiArray::SharedPtr msg){
    // 外部残差：使用定时器直接调用 step()
    ext_res = msg->data;
  }

  std::vector<double> ext_res;

  std::vector<double> build_residual(){
    if (mode=="external" && !ext_res.empty()) return ext_res;
    size_t n = q.size(); if (n==0) return std::vector<double>(residual_dim, 0.0);
    // 提供两种模式：模型力矩残差或速度预测残差
    if (use_model_residual && tau_in.size()==n){
      Eigen::MatrixXd M; Eigen::VectorXd C,G;
      dyn.compute_dyn(q, dq, M, C, G);
      // 通过倒向差分估计关节加速度
      std::vector<double> qdd(n,0.0);
      if (q_hist.size()>=3){
        auto& q_k  = q_hist[q_hist.size()-1];
        auto& q_k1 = q_hist[q_hist.size()-2];
        auto& q_k2 = q_hist[q_hist.size()-3];
        for (size_t i=0;i<n; ++i){
          qdd[i] = (q_k[i] - 2*q_k1[i] + q_k2[i])/(dt*dt);
        }
      }
      Eigen::VectorXd qddv = Eigen::Map<Eigen::VectorXd>(qdd.data(), n);
      Eigen::VectorXd tau_model = M*qddv + C + G;
      Eigen::VectorXd tau_meas  = Eigen::Map<Eigen::VectorXd>(tau_in.data(), n);
      Eigen::VectorXd r = tau_meas - tau_model;
      std::vector<double> out(residual_dim, 0.0);
      for (int i=0;i<std::min<int>(residual_dim, r.size()); ++i) out[i]=r(i);
      return out;
    } else {
      // 基于匀速预测模型计算关节位置残差
      std::vector<double> out(residual_dim, 0.0);
      for (int i=0;i<std::min<int>(residual_dim, (int)n); ++i){
        double qpred = q[i] + dq[i]*dt;
        out[i] = q[i] - qpred; // 残差创新量
      }
      return out;
    }
  }

  void step(){
    std::vector<double> r = build_residual();
    if ((int)r.size()<residual_dim) r.resize(residual_dim, 0.0);
    std_msgs::msg::Float64MultiArray rmsg; rmsg.data=r; pub_res->publish(rmsg);
    std_msgs::msg::Float64MultiArray cpmsg, anmsg;
    cpmsg.data.resize(residual_dim); anmsg.data.resize(residual_dim);
    for (int i=0;i<residual_dim; ++i){
      auto res = bocpds[i].step(r[i]);
      cpmsg.data[i]=res.first;
      anmsg.data[i]=res.second;
    }
    pub_cp->publish(cpmsg);
    pub_an->publish(anmsg);
  }
};

} // 命名空间 anomaly_bocpd_monitor 结束
