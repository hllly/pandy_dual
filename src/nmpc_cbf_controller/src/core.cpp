// 作者: hll（联系: 1757853547@qq.com）
// 功能: 实现 NMPC+CBF 控制器的 KDL 接口、LQR 求解与 CBF 投影细节
#include "nmpc_cbf_controller/core.hpp"
#include <urdf_parser/urdf_parser.h>
#include <algorithm>

namespace nmpc {

bool KDLModel::init_from_urdf(const std::string& urdf_xml, const std::string& base, const std::string& tip){
  // 解析 URDF，并构建 KDL 链路与雅可比求解器
  if (urdf_xml.empty()) return false;
  if (!kdl_parser::treeFromString(urdf_xml, tree_)) return false;
  if (!tree_.getChain(base, tip, chain_)) return false;
  jac_ = std::make_unique<KDL::ChainJntToJacSolver>(chain_);
  dof_ = chain_.getNrOfJoints();
  joint_names_.clear();
  for (unsigned int i=0;i<chain_.getNrOfSegments(); ++i){
    const auto& j = chain_.getSegment(i).getJoint();
    if (j.getType()!=KDL::Joint::None) joint_names_.push_back(j.getName());
  }
  return true;
}

Eigen::MatrixXd KDLModel::jacobian(const std::vector<double>& q){
  // 根据当前关节角生成雅可比矩阵（6×dof）
  KDL::JntArray qk(dof_);
  for (size_t i=0;i<dof_; ++i) qk(i) = (i<q.size()? q[i] : 0.0);
  KDL::Jacobian Jk(dof_); jac_->JntToJac(qk, Jk);
  Eigen::MatrixXd J(6,dof_);
  for (size_t c=0;c<dof_; ++c) for (int r=0;r<6; ++r) J(r,c) = Jk(r,c);
  return J;
}

// ---------- LQR ----------
void LQR::configure(int n, int N, double dt, const Weights& w){
  // 构建积分器模型的离散系统矩阵，并缓存权重向量
  n_ = n; N_ = N; dt_ = dt;
  A_ = Eigen::MatrixXd::Identity(n_, n_);
  B_ = dt_ * Eigen::MatrixXd::Identity(n_, n_);
  q_diag_  = Eigen::Map<const Eigen::VectorXd>(w.q.data(),  w.q.size());
  qf_diag_ = Eigen::Map<const Eigen::VectorXd>(w.qf.data(), w.qf.size());
  r_diag_  = Eigen::Map<const Eigen::VectorXd>(w.r.data(),  w.r.size());
  if (q_diag_.size()!=n_) q_diag_ = Eigen::VectorXd::Ones(n_);
  if (qf_diag_.size()!=n_) qf_diag_ = 10.0*Eigen::VectorXd::Ones(n_);
  if (r_diag_.size()!=n_) r_diag_ = 0.1*Eigen::VectorXd::Ones(n_);
}

Eigen::VectorXd LQR::compute_u(const Eigen::VectorXd& x, const Eigen::VectorXd& x_ref){
  // 采用有限时域 Riccati 迭代，计算首个控制量
  Eigen::MatrixXd Q = q_diag_.asDiagonal();
  Eigen::MatrixXd R = r_diag_.asDiagonal();
  Eigen::MatrixXd P = qf_diag_.asDiagonal();
  Eigen::MatrixXd K = Eigen::MatrixXd::Zero(n_, n_);
  // 虽然积分器模型稳态增益可固定，这里仍执行反向迭代以匹配终端权重
  for (int k=N_-1; k>=0; --k){
    Eigen::MatrixXd S = R + B_.transpose() * P * B_;
    Eigen::MatrixXd S_inv = S.inverse();
    K = S_inv * B_.transpose() * P * A_;
    P = Q + A_.transpose() * P * (A_ - B_ * K);
  }
  Eigen::VectorXd u = -K * (x - x_ref);
  // 若幅值过大，则按比例缩放以避免突跳
  double max_abs = u.cwiseAbs().maxCoeff();
  if (max_abs > 5.0) u *= (5.0 / max_abs);
  return u;
}

// ---------- CBF projector ----------
void CBFProjector::configure(double alpha, const Limits& lim){
  alpha_ = alpha; lim_ = lim;
}

Eigen::VectorXd CBFProjector::project_halfspaces(const Eigen::VectorXd& u_in,
                                     const std::vector<Eigen::VectorXd>& A,
                                     const std::vector<double>& b,
                                     const Eigen::VectorXd& umin,
                                     const Eigen::VectorXd& umax,
                                     int iters){
  Eigen::VectorXd u = u_in;
  // 初始先投影到速度盒约束
  for (int i=0;i<u.size(); ++i){
    if (i < umin.size()) u(i) = std::max(umin(i), u(i));
    if (i < umax.size()) u(i) = std::min(umax(i), u(i));
  }
  // 基于循环投影迭代满足半空间约束 a^T u ≥ b
  for (int it=0; it<iters; ++it){
    for (size_t j=0;j<A.size(); ++j){
      const Eigen::VectorXd& a = A[j];
      double aj = a.dot(u);
      if (aj < b[j]){
        double step = (b[j] - aj) / a.squaredNorm();
        u = u + step * a;
      }
      // 再次施加盒约束，避免离界
      for (int i=0;i<u.size(); ++i){
        if (i < umin.size()) u(i) = std::max(umin(i), u(i));
        if (i < umax.size()) u(i) = std::min(umax(i), u(i));
      }
    }
  }
  return u;
}

Eigen::VectorXd CBFProjector::project(const Eigen::VectorXd& u_nom, const Eigen::VectorXd& q){
  const int n = u_nom.size();
  // 构造关节限位 CBF 的半空间约束：
  // 下限: h=q-q_min≥0 → hdot=qdot≥-αh → [1 0 ..]·u ≥ -α(q - q_min)
  // 上限: h=q_max-q≥0 → hdot=-qdot≥-αh → [-1 0 ..]·u ≥ -α(q_max - q)
  std::vector<Eigen::VectorXd> A;
  std::vector<double> b;
  if (!lim_.q_min.empty() && !lim_.q_max.empty()){
    for (int i=0;i<n; ++i){
      Eigen::VectorXd ai = Eigen::VectorXd::Zero(n);
      // 下限半空间
      ai(i) = 1.0;
      A.push_back(ai);
      double bi = -alpha_ * (q(i) - lim_.q_min[i]);
      b.push_back(bi);
      // 上限半空间
      ai = Eigen::VectorXd::Zero(n);
      ai(i) = -1.0;
      A.push_back(ai);
      bi = -alpha_ * (lim_.q_max[i] - q(i));
      b.push_back(bi);
    }
  }
  Eigen::VectorXd umin = lim_.u_min.empty() ? Eigen::VectorXd::Constant(n, -1e9) : Eigen::Map<const Eigen::VectorXd>(lim_.u_min.data(), n);
  Eigen::VectorXd umax = lim_.u_max.empty() ? Eigen::VectorXd::Constant(n,  1e9) : Eigen::Map<const Eigen::VectorXd>(lim_.u_max.data(), n);

  return project_halfspaces(u_nom, A, b, umin, umax, 20);
}

// ---------- Controller ----------
bool Controller::init_from_urdf(const std::string& urdf_xml, const std::string& base, const std::string& tip, const Config& cfg){
  cfg_ = cfg;
  if (!model_.init_from_urdf(urdf_xml, base, tip)) return false;
  dof_ = model_.dof();
  // 对权重与约束进行补齐，确保与自由度一致
  Weights w = cfg_.w;
  auto pad = [&](std::vector<double>& v, double val){
    if (v.empty()) v.resize(dof_, val);
    if (v.size()==1) v = std::vector<double>(dof_, v[0]);
    if (v.size()!=dof_) v.resize(dof_, v.back());
  };
  pad(w.q,  1.0); pad(w.qf, 10.0); pad(w.r, 0.1);
  Limits lim = cfg_.lim;
  pad(lim.q_min, -1e9); pad(lim.q_max,  1e9);
  pad(lim.u_min, -1.0); pad(lim.u_max,  1.0);
  // 覆盖配置
  cfg_.w = w; cfg_.lim = lim;
  // 初始化 LQR 与 CBF 模块
  lqr_.configure(dof_, cfg_.horizon_N, cfg_.dt, w);
  cbf_.configure(cfg_.cbf_alpha, lim);
  // 默认目标设为当前位置（节点启动后会更新）
  q_des_ = std::vector<double>(dof_, 0.0);
  return true;
}

Eigen::VectorXd Controller::vec(const std::vector<double>& v) const { return Eigen::Map<const Eigen::VectorXd>(v.data(), v.size()); }
std::vector<double> Controller::vec(const Eigen::VectorXd& v) const { return std::vector<double>(v.data(), v.data()+v.size()); }

Eigen::VectorXd Controller::pseudo_joint_target(const std::vector<double>& q){
  // 利用解析速度法，构造指向期望姿态的小步长关节目标
  Eigen::MatrixXd J = model_.jacobian(q);
  // 这里直接构造目标 twist: v = [Kp_pos·pos_des_, Kp_rot·w_des_]
  // 为避免依赖 FK，本实现假设 pos_des_、w_des_ 由上层已经是误差量
  Eigen::Matrix<double,6,1> v; v.setZero();
  v(0)=cfg_.pose_kp_pos*pos_des_(0); v(1)=cfg_.pose_kp_pos*pos_des_(1); v(2)=cfg_.pose_kp_pos*pos_des_(2);
  v(3)=cfg_.pose_kp_rot*w_des_(0); v(4)=cfg_.pose_kp_rot*w_des_(1); v(5)=cfg_.pose_kp_rot*w_des_(2);
  // 采用阻尼伪逆求解增量
  double lam=1e-3;
  Eigen::MatrixXd JJt = J*J.transpose();
  Eigen::MatrixXd pinv = J.transpose() * (JJt + lam*lam*Eigen::MatrixXd::Identity(6,6)).inverse();
  Eigen::VectorXd dq = pinv * v * cfg_.dt * cfg_.horizon_N; // 将 twist 积分到关节空间
  Eigen::VectorXd qref = vec(q) + dq;
  return qref;
}

std::vector<double> Controller::step(const std::vector<double>& q, const std::vector<double>& dq){
  Eigen::VectorXd x = vec(q);
  Eigen::VectorXd xr = cfg_.use_pose_target ? pseudo_joint_target(q)
                                            : vec(q_des_);
  Eigen::VectorXd u_nom = lqr_.compute_u(x, xr);
  // 根据配置决定是否执行 CBF 投影
  Eigen::VectorXd u = cfg_.enable_cbf ? cbf_.project(u_nom, x) : u_nom;
  return vec(u);
}

} // 命名空间 nmpc 结束
