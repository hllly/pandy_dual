// 作者: pj（联系: 1757853547@qq.com）
// 功能: Spirgrip 控制核心定义（弹性抓手控制）
#pragma once
#include <Eigen/Dense>
#include <vector>
#include <cmath>
#include <algorithm>

namespace spir {

struct Params {
  // 几何参数
  int num_tendons{3};
  double radius{0.01};      // [m] tendon circle radius
  double length{0.15};      // [m] rod length
  // 刚度（弯曲/扭转）
  double Bx{0.5};   // [Nm^2]
  double By{0.5};   // [Nm^2]
  double Bz{0.02};  // [Nm^2] torsion
  // 张力范围
  double T_min{1.0}; // [N] min/pre-tension
  double T_max{30.0}; // [N]
  // 默认的 MPC 与观测器参数
  int mpc_horizon{5};
  double dt{0.02};
  double w_tip_pos{10.0};
  double w_tip_rot{3.0};
  double w_kappa{0.1};
  double w_tension{1e-3};
  int mpc_iters{5};
  double obs_gain{0.4}; // 观测器增益（Luenberger 型）
  // 腱线角度（单位度）；为空时自动等间距
  std::vector<double> tendon_angles_deg{};
};

struct State {
  // 常曲率应变：kappa = [kx, ky, kz]
  Eigen::Vector3d kappa = Eigen::Vector3d::Zero();
  // 估计张力（单位 N）
  Eigen::VectorXd tension;
  // 末端位姿（基坐标系下），T = [R|t]
  Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
  Eigen::Vector3d p = Eigen::Vector3d::Zero();
};

// 工具函数：so(3) 空间的 hat/vee 映射
inline Eigen::Matrix3d hat(const Eigen::Vector3d& w){
  Eigen::Matrix3d W; W << 0, -w.z(), w.y(), w.z(), 0, -w.x(), -w.y(), w.x(), 0; return W;
}

// 在 SE(3) 空间中针对常量 twist [w; v]、长度 s 的指数映射
inline void se3Exp(const Eigen::Vector3d& w, const Eigen::Vector3d& v, double s, Eigen::Matrix3d& R, Eigen::Vector3d& p){
  double th = w.norm();
  Eigen::Matrix3d I = Eigen::Matrix3d::Identity();
  if (th < 1e-9){
    R = I;
    p = v * s;
    return;
  }
  Eigen::Vector3d a = w / th;
  Eigen::Matrix3d Ahat = hat(a);
  R = I + std::sin(th*s)*Ahat + (1-std::cos(th*s))*(Ahat*Ahat);
  // 左雅可比矩阵（SO(3)）
  Eigen::Matrix3d J = (std::sin(th*s)/(th))*I + (1-std::sin(th*s)/(th*s))*a*a.transpose() + ((1-std::cos(th*s))/(th))*Ahat;
  p = J * v;
}

// 常应变 Cosserat 杆运动学（无剪切/伸长）：v = e_z, w = kappa
inline void fk_constant_strain(const Eigen::Vector3d& kappa, double L, Eigen::Matrix3d& R, Eigen::Vector3d& p){
  Eigen::Vector3d w = kappa;
  Eigen::Vector3d v(0,0,1); // 材料坐标系 z 轴指向前方
  se3Exp(w, v, L, R, p);
}

// 腱力矩映射：M = A * T，A ∈ R^{3×m}
// 假设腱线位于半径 r 的圆周，角度 theta_i 分布于 XY 平面并沿 +Z 方向排列
inline void tendon_mapping(double r, const std::vector<double>& theta_rad, Eigen::MatrixXd& A){
  const int m = static_cast<int>(theta_rad.size());
  A = Eigen::MatrixXd::Zero(3, m);
  for (int i=0;i<m;++i){
    double th = theta_rad[i];
    // 第 i 根腱在偏移量 (r cos th, r sin th) 处沿 +Z 方向施力，产生绕 X/Y 的力矩
    // 叉乘关系 r × F = [ y*Fz, -x*Fz, 0 ]
    double x = r*std::cos(th), y = r*std::sin(th);
    A(0,i) = y;   // 绕 X 轴的力矩 Mx = y * T_i
    A(1,i) = -x;  // 绕 Y 轴的力矩 My = -x * T_i
    A(2,i) = 0.0; // 默认忽略绕 Z 轴的力矩 Mz（无缠绕情况，可按需启用）
  }
}

// 张力分配：求解 min ||A T - M||^2 + rho||T - Tref||^2，约束 T_min ≤ T ≤ T_max
inline Eigen::VectorXd allocate_tension(const Eigen::MatrixXd& A, const Eigen::Vector3d& M,
                                        double T_min, double T_max, double rho=1e-6, const Eigen::VectorXd* Tref=nullptr){
  const int m = A.cols();
  Eigen::MatrixXd H = A.transpose()*A + rho*Eigen::MatrixXd::Identity(m,m);
  Eigen::VectorXd g = A.transpose()*M;
  if (Tref){
    H += rho*Eigen::MatrixXd::Identity(m,m);
    g += rho*(*Tref);
  }
  Eigen::VectorXd T = H.ldlt().solve(g);
  // 边界裁剪并对自由集合做一次校正
  for (int i=0;i<m;++i) T(i) = std::clamp(T(i), T_min, T_max);
  // 更新自由集合
  std::vector<int> free_idx;
  for (int i=0;i<m;++i) if (T(i)>T_min+1e-9 && T(i)<T_max-1e-9) free_idx.push_back(i);
  if (!free_idx.empty()){
    Eigen::MatrixXd Af(A.rows(), free_idx.size());
    for (size_t k=0;k<free_idx.size();++k) Af.col(k) = A.col(free_idx[k]);
    Eigen::VectorXd rhs = M - A * T;
    Eigen::VectorXd d = Af.colPivHouseholderQr().solve(rhs);
    for (size_t k=0;k<free_idx.size();++k) T(free_idx[k]) += d(k);
    for (int i=0;i<m;++i) T(i) = std::clamp(T(i), T_min, T_max);
  }
  return T;
}

// 常应变 Cosserat-MPC，决策变量为三维 kappa，采用简化的高斯-牛顿递推
struct MPC {
  Params p;
  Eigen::Vector3d kappa; // 工作副本
  Eigen::MatrixXd A;     // 腱映射矩阵
  Eigen::VectorXd Tref;

  void configure(const Params& params, const std::vector<double>& thetas){
    p = params;
    std::vector<double> rad = thetas;
    if (rad.empty()){
      rad.resize(p.num_tendons);
      for (int i=0;i<p.num_tendons;++i) rad[i] = 2.0*M_PI * i / p.num_tendons;
    } else {
      for (auto& x : rad) x = x; // 假定输入已为弧度
    }
    tendon_mapping(p.radius, rad, A);
    Tref = Eigen::VectorXd::Constant(p.num_tendons, (p.T_min + p.T_max)*0.5);
    kappa.setZero();
  }

  // 针对 kappa 的代价与梯度（有限差分近似）
  double cost(const Eigen::Vector3d& kap, const Eigen::Vector3d& p_des, const Eigen::Vector3d& rotvec_des){
    Eigen::Matrix3d R; Eigen::Vector3d tip;
    fk_constant_strain(kap, p.length, R, tip);
    // 末端位置误差
    double J = p.w_tip_pos * (tip - p_des).squaredNorm();
    // 姿态误差（旋转向量形式）
    Eigen::AngleAxisd aa(R); Eigen::Vector3d rv = aa.axis() * aa.angle();
    J += p.w_tip_rot * (rv - rotvec_des).squaredNorm();
    // 张力正则项
    Eigen::Vector3d M; M << p.Bx*kap.x(), p.By*kap.y(), p.Bz*kap.z();
    Eigen::VectorXd T = allocate_tension(A, M, p.T_min, p.T_max, 1e-6, &Tref);
    J += p.w_tension * T.squaredNorm();
    // 应变正则项
    J += p.w_kappa * kap.squaredNorm();
    return J;
  }

  Eigen::Vector3d step(const Eigen::Vector3d& p_des, const Eigen::Vector3d& rotvec_des){
    Eigen::Vector3d x = kappa;
    const double eps = 1e-4;
    for (int it=0; it<p.mpc_iters; ++it){
      // 有限差分梯度
      double J0 = cost(x, p_des, rotvec_des);
      Eigen::Vector3d g;
      for (int i=0;i<3;++i){
        Eigen::Vector3d xp = x; xp(i) += eps;
        Eigen::Vector3d xm = x; xm(i) -= eps;
        g(i) = (cost(xp, p_des, rotvec_des) - cost(xm, p_des, rotvec_des)) / (2*eps);
      }
      double alpha = 0.5;
      Eigen::Vector3d x_new = x - alpha * g;
      // 简易信赖域
      if ((x_new - x).norm() > 0.5) x_new = x + 0.5*(x_new - x).normalized();
      x = x_new;
    }
    kappa = x;
    return kappa;
  }
};

// 采用 Luenberger 型观测器，在提供末端位姿时校正 kappa
inline void observer_update(State& st, const Params& p, const Eigen::Vector3d* tip_pos_meas, const Eigen::Vector3d* rotvec_meas){
  Eigen::Matrix3d R; Eigen::Vector3d tip;
  fk_constant_strain(st.kappa, p.length, R, tip);
  if (tip_pos_meas){
    Eigen::Vector3d e = (*tip_pos_meas) - tip;
    st.kappa += p.obs_gain * Eigen::Vector3d(e.x(), e.y(), 0.0) / std::max(1e-3, p.length); // 校正弯曲分量
  }
  if (rotvec_meas){
    Eigen::AngleAxisd aa(R); Eigen::Vector3d rv = aa.axis() * aa.angle();
    Eigen::Vector3d e = (*rotvec_meas) - rv;
    st.kappa += p.obs_gain * Eigen::Vector3d(0.0, 0.0, e.z()) / std::max(1e-3, p.length);
  }
  // 重新计算末端位姿
  fk_constant_strain(st.kappa, p.length, st.R, st.p);
}

// 沿 s ∈ [0, L] 采样形状曲线
inline void sample_shape(const Eigen::Vector3d& kappa, double L, int n, std::vector<Eigen::Vector3d>& pts){
  pts.clear(); pts.reserve(n+1);
  Eigen::Matrix3d R; Eigen::Vector3d p;
  for (int i=0;i<=n; ++i){
    double s = L * (double(i)/double(n));
    fk_constant_strain(kappa, s, R, p);
    pts.push_back(p);
  }
}

} // 命名空间 spir 结束
