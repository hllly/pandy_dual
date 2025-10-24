// 作者: hll（联系: 1757853547@qq.com）
// 功能: 运动学工具（pkg 版）
#pragma once
#include <Eigen/Dense>
struct RobotKinematics {
  void forwardKinematics(const Eigen::Matrix<double,6,1>& q, Eigen::Matrix3d& R, Eigen::Vector3d& p) const {
    (void)q; R = Eigen::Matrix3d::Identity(); p = Eigen::Vector3d::Zero();
  }
  Eigen::Matrix<double,6,6> spatialJacobian(const Eigen::Matrix<double,6,1>& q) const {
    (void)q; Eigen::Matrix<double,6,6> J; J.setIdentity(); return J;
  }
};
