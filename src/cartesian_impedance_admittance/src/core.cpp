// 作者: hll（联系: 1757853547@qq.com）
// 功能: 实现笛卡尔阻抗/Admittance 核心算法与辅助函数
#include "cartesian_impedance_admittance/core.hpp"
#include <urdf_parser/urdf_parser.h>
#include <cmath>

namespace cia {

Eigen::Matrix<double,6,1> Core::twist_from_kdl(const KDL::Twist& t){
  Eigen::Matrix<double,6,1> v; v << t.vel.x(), t.vel.y(), t.vel.z(), t.rot.x(), t.rot.y(), t.rot.z(); return v;
}
KDL::Twist Core::twist_to_kdl(const Eigen::Matrix<double,6,1>& v){
  return KDL::Twist(KDL::Vector(v(0),v(1),v(2)), KDL::Vector(v(3),v(4),v(5)));
}
Eigen::Matrix<double,6,6> Core::diag6(const Six& s){
  Eigen::Matrix<double,6,6> D = Eigen::Matrix<double,6,6>::Zero();
  auto a = s.to_array();
  for (int i=0;i<6;++i) D(i,i)=a[i];
  return D;
}
Six Core::saturate6(const Six& x, const Six& lim){
  Six y=x;
  auto sat=[](double v,double m){ return std::max(-std::abs(m), std::min(std::abs(m), v)); };
  y.x  = sat(y.x,  lim.x);
  y.y  = sat(y.y,  lim.y);
  y.z  = sat(y.z,  lim.z);
  y.rx = sat(y.rx, lim.rx);
  y.ry = sat(y.ry, lim.ry);
  y.rz = sat(y.rz, lim.rz);
  return y;
}
Six Core::lpf_update(const Six& x){
  Six y = wrench_lpf_.state;
  double alpha = dt_ / (wrench_lpf_.tau + dt_);
  y.x  += alpha * (x.x  - y.x);
  y.y  += alpha * (x.y  - y.y);
  y.z  += alpha * (x.z  - y.z);
  y.rx += alpha * (x.rx - y.rx);
  y.ry += alpha * (x.ry - y.ry);
  y.rz += alpha * (x.rz - y.rz);
  wrench_lpf_.state = y;
  return y;
}

bool Core::init_from_urdf(const std::string& urdf_xml, const std::string& base, const std::string& tip, double dt){
  dt_ = dt;
  if (urdf_xml.empty()) return false;
  if (!kdl_parser::treeFromString(urdf_xml, tree_)) return false;
  if (!tree_.getChain(base, tip, chain_)) return false;
  build_joint_mapping();
  dof_ = chain_.getNrOfJoints();

  q_.resize(dof_); dq_.resize(dof_); ddq_.resize(dof_);
  M_.resize(dof_); C_.resize(dof_); G_.resize(dof_);

  fk_pos_ = std::make_unique<KDL::ChainFkSolverPos_recursive>(chain_);
  fk_vel_ = std::make_unique<KDL::ChainFkSolverVel_recursive>(chain_);
  jac_    = std::make_unique<KDL::ChainJntToJacSolver>(chain_);
  dyn_    = std::make_unique<KDL::ChainDynParam>(chain_, KDL::Vector(0,0,-9.81));

  // 初始化默认参考
  x_cmd_ = KDL::Frame::Identity();
  x_off_ = KDL::Frame::Identity();
  x_ref_ = KDL::Frame::Identity();
  xdot_ref_.setZero();

  return true;
}

void Core::build_joint_mapping(){
  joint_names_.clear(); name_to_idx_.clear();
  int idx=0;
  for (unsigned int i=0;i<chain_.getNrOfSegments();++i){
    const auto& j = chain_.getSegment(i).getJoint();
    if (j.getType()!=KDL::Joint::None){
      joint_names_.push_back(j.getName());
      name_to_idx_[j.getName()] = idx++;
    }
  }
}

void Core::set_state(const std::vector<double>& q, const std::vector<double>& dq){
  for (size_t i=0;i<dof_;++i){ q_(i)=q[i]; dq_(i)=dq[i]; }
  // 前向运动学计算当前末端位姿
  fk_pos_->JntToCart(q_, x_now_);
  // 通过雅可比近似末端 twist
  KDL::Jacobian J(dof_); jac_->JntToJac(q_, J);
  Eigen::Matrix<double,6,1> dq_e = Eigen::Map<const Eigen::VectorXd>(dq.data(), dq.size());
  xdot_now_ = Eigen::Map<Eigen::Matrix<double,6,1>>(J.data.data()) * dq_e; // 注意：KDL::Jacobian 使用列主序存储，此处进行了简化
  has_state_ = true;
}

void Core::set_external_wrench(const Six& wrench){
  wrench_meas_ = wrench;
}

void Core::set_target_pose(const KDL::Frame& pose, const Eigen::Matrix<double,6,1>& twist){
  x_cmd_ = pose;
  xdot_cmd_ = twist;
  has_target_ = true;
}

void Core::hold_current_as_target(){
  x_cmd_ = x_now_;
  x_off_vec_.setZero();
  x_off_dot_.setZero();
  x_ref_ = x_cmd_;
  xdot_ref_.setZero();
  has_target_ = true;
}

KDL::Frame Core::compose(const KDL::Frame& base, const Eigen::Matrix<double,6,1>& small){
  // 一阶近似：在基坐标系内平移 small[0:3]，旋转 small[3:6]
  KDL::Vector dp(small(0),small(1),small(2));
  double th = small.tail<3>().norm();
  KDL::Rotation dR = (th<1e-9) ? KDL::Rotation::Identity()
                               : KDL::Rotation::Rot(KDL::Vector(small(3)/th, small(4)/th, small(5)/th), th);
  KDL::Frame dF(dR, dp);
  return base * dF;
}

std::vector<double> Core::step(){
  std::vector<double> tau(dof_, 0.0);
  if (!has_state_ || !has_target_) return tau;

  // 1) 计算雅可比矩阵
  KDL::Jacobian J_kdl(dof_); jac_->JntToJac(q_, J_kdl);
  Eigen::Matrix<double,6,Eigen::Dynamic> J(6, dof_);
  for (size_t c=0;c<dof_;++c){
    for (int r=0;r<6;++r) J(r,c) = J_kdl(r,c);
  }

  // 2) Admittance：依据外部力更新偏移量
  Six w = lpf_update(saturate6(wrench_meas_, lims_.max_wrench));
  if (adm_.enable){
    // 质量-阻尼-刚度模型：M * ẍ_off + D * ẋ_off + K * x_off = w
    Eigen::Matrix<double,6,6> Mv = diag6(adm_.mass);
    Eigen::Matrix<double,6,6> Dv = diag6(adm_.damping);
    Eigen::Matrix<double,6,6> Kv = diag6(adm_.stiffness);
    Eigen::Matrix<double,6,1> w6; auto a=w.to_array(); for(int i=0;i<6;++i) w6(i)=a[i];

    Eigen::Matrix<double,6,1> x_off_ddot = Mv.ldlt().solve(w6 - Dv * x_off_dot_ - Kv * x_off_vec_);
    x_off_dot_ += x_off_ddot * dt_;
    // 限幅偏移速度
    Eigen::Matrix<double,6,1> vlim; auto vl = lims_.max_vel.to_array(); for(int i=0;i<6;++i) vlim(i)=std::abs(vl[i]);
    for(int i=0;i<6;++i) x_off_dot_(i) = std::clamp(x_off_dot_(i), -vlim(i), vlim(i));

    x_off_vec_ += x_off_dot_ * dt_;
    // 限幅偏移量
    Eigen::Matrix<double,6,1> xlim; auto xl = lims_.max_offset.to_array(); for(int i=0;i<6;++i) xlim(i)=std::abs(xl[i]);
    for(int i=0;i<6;++i) x_off_vec_(i) = std::clamp(x_off_vec_(i), -xlim(i), xlim(i));
  } else {
    x_off_vec_.setZero();
    x_off_dot_.setZero();
  }

  // 3) 合成最终参考位姿与速度
  x_ref_ = compose(x_cmd_, x_off_vec_);
  xdot_ref_ = xdot_cmd_ + x_off_dot_;

  // 4) 计算笛卡尔阻抗产生的末端力
  // 使用 KDL::diff 计算 SE(3) 位姿误差
  KDL::Twist e_tw_kdl = KDL::diff(x_now_, x_ref_); // 位姿误差 e = x_ref - x_now（遵循 KDL 的符号约定）
  Eigen::Matrix<double,6,1> e = twist_from_kdl(e_tw_kdl);
  // 限制位置误差，防止过大偏移
  auto pe_lim = lims_.max_pos_err.to_array();
  for (int i=0;i<3;++i) e(i) = std::clamp(e(i), -std::abs(pe_lim[i]), std::abs(pe_lim[i]));

  Eigen::Matrix<double,6,1> e_dot = xdot_ref_ - xdot_now_;
  Eigen::Matrix<double,6,6> K = diag6(imp_.stiffness);
  Eigen::Matrix<double,6,6> D = diag6(imp_.damping);

  Eigen::Matrix<double,6,1> W = K * e + D * e_dot; // 如需积分项，可在此叠加 Ki

  // 5) 关节力矩：tau = J^T W + N τ_ns + G
  // 5.1 阻尼化的零空间投影 N = I - J^T (J J^T + λ^2 I)^{-1} J
  double lam = std::max(1e-6, ns_.damping_lambda);
  Eigen::Matrix<double,6,6> JJt = J * J.transpose();
  Eigen::Matrix<double,6,6> inv = (JJt + lam*lam*Eigen::Matrix<double,6,6>::Identity()).inverse();
  Eigen::MatrixXd N = Eigen::MatrixXd::Identity(dof_, dof_) - J.transpose() * inv * J;

  // 5.2 零空间姿态控制
  Eigen::VectorXd tau_ns = Eigen::VectorXd::Zero(dof_);
  if (!ns_.q_des.empty()){
    Eigen::VectorXd qd = Eigen::Map<const Eigen::VectorXd>(ns_.q_des.data(), ns_.q_des.size());
    Eigen::VectorXd q(dof_), dq(dof_);
    for (size_t i=0;i<dof_;++i){ q(i)=q_(i); dq(i)=dq_(i); }
    tau_ns = ns_.kp * (qd - q) - ns_.kd * dq;
  }

  // 5.3 叠加重力与科氏力
  dyn_->JntToCoriolis(q_, dq_, C_);
  dyn_->JntToGravity(q_, G_);

  Eigen::VectorXd tau_e = J.transpose() * W + N * tau_ns;
  for (size_t i=0;i<dof_;++i){
    double t = tau_e(i) + C_(i) + G_(i);
    double lim = tau_limit_;
    t = std::clamp(t, -lim, lim);
    tau[i] = t;
  }

  return tau;
}

} // 命名空间 cia 结束
