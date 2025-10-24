// 作者: hll（联系: 1757853547@qq.com）
// 功能: SE(3) 智能阻抗控制数学工具
#pragma once
#include <Eigen/Dense>
#include <algorithm>
#include <cmath>

// === SO(3)/SE(3) 基元：hat/vee、Exp/Log、左雅可比、Adjoint、几何误差 ===
namespace se3 {

inline Eigen::Matrix3d hat(const Eigen::Vector3d& w){
  Eigen::Matrix3d W;
  W <<    0, -w.z(),  w.y(),
        w.z(),    0, -w.x(),
       -w.y(),  w.x(),    0;
  return W;
}
inline Eigen::Vector3d vee(const Eigen::Matrix3d& W){
  return {W(2,1), W(0,2), W(1,0)};
}

inline Eigen::Matrix3d ExpSO3(const Eigen::Vector3d& phi){
  const double th = phi.norm();
  if (th < 1e-9) {
    return Eigen::Matrix3d::Identity() + hat(phi);
  }
  Eigen::Matrix3d Ph = hat(phi);
  return Eigen::Matrix3d::Identity()
       + (std::sin(th)/th) * Ph
       + ((1.0-std::cos(th))/(th*th)) * (Ph*Ph);
}
inline Eigen::Vector3d LogSO3(const Eigen::Matrix3d& R){
  double cos_th = (R.trace()-1.0)*0.5;
  cos_th = std::max(-1.0, std::min(1.0, cos_th));
  double th = std::acos(cos_th);
  if (th < 1e-9) return Eigen::Vector3d::Zero();
  Eigen::Vector3d v = vee(R - R.transpose()) * 0.5;
  return v * (th/std::sin(th));
}

// 左雅可比 V 及其近似逆 V^{-1}
inline Eigen::Matrix3d V_SO3(const Eigen::Vector3d& phi){
  const double th = phi.norm();
  Eigen::Matrix3d I = Eigen::Matrix3d::Identity();
  if (th < 1e-9) {
    return I + 0.5*hat(phi);
  }
  Eigen::Matrix3d Ph = hat(phi);
  return I
      + (1-std::cos(th))/(th*th) * Ph
      + (th - std::sin(th))/(th*th*th) * (Ph*Ph);
}
inline Eigen::Matrix3d Vinv_SO3(const Eigen::Vector3d& phi){
  const double th = phi.norm();
  Eigen::Matrix3d I = Eigen::Matrix3d::Identity();
  if (th < 1e-4) { // 小角度展开
    return I - 0.5*hat(phi) + (1.0/12.0)*(hat(phi)*hat(phi));
  }
  // Barfoot (2017) 解析近似
  Eigen::Matrix3d Ph = hat(phi);
  const double a = 0.5;
  const double b = (1.0/(th*th))*(1.0 - th*std::sin(th)/(2.0*(1-std::cos(th))));
  return I - a*Ph + b*(Ph*Ph);
}

// SE(3) Exp/Log
inline Eigen::Matrix4d ExpSE3(const Eigen::Matrix<double,6,1>& xi){
  Eigen::Vector3d rho = xi.head<3>();
  Eigen::Vector3d phi = xi.tail<3>();
  Eigen::Matrix3d R = ExpSO3(phi);
  Eigen::Matrix3d V = V_SO3(phi);
  Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
  T.topLeftCorner<3,3>() = R;
  T.topRightCorner<3,1>() = V * rho;
  return T;
}
inline Eigen::Matrix<double,6,1> LogSE3(const Eigen::Matrix4d& T){
  Eigen::Matrix<double,6,1> xi; xi.setZero();
  Eigen::Matrix3d R = T.topLeftCorner<3,3>();
  Eigen::Vector3d p = T.topRightCorner<3,1>();
  Eigen::Vector3d phi = LogSO3(R);
  Eigen::Vector3d rho = Vinv_SO3(phi) * p;
  xi << rho, phi;
  return xi;
}

// Adjoint：twist/wrench 坐标系变换
inline Eigen::Matrix<double,6,6> Adjoint(const Eigen::Matrix3d& R, const Eigen::Vector3d& p){
  Eigen::Matrix<double,6,6> Ad; Ad.setZero();
  Ad.topLeftCorner<3,3>() = R;
  Ad.bottomRightCorner<3,3>() = R;
  Ad.bottomLeftCorner<3,3>() = hat(p) * R;
  return Ad;
}

// 几何误差 e=[rho;phi]，rho = V(phi)^{-1}(p_d - p), phi = Log(R_d R^T)
inline Eigen::Matrix<double,6,1> se3Error(const Eigen::Matrix3d& R, const Eigen::Vector3d& p,
                                          const Eigen::Matrix3d& Rd, const Eigen::Vector3d& pd){
  Eigen::Vector3d phi = LogSO3(Rd * R.transpose());
  Eigen::Vector3d rho = Vinv_SO3(phi) * (pd - p);
  Eigen::Matrix<double,6,1> e; e << rho, phi; return e;
}

} // namespace se3
