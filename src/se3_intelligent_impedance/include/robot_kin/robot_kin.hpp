// 作者: hll（联系: 1757853547@qq.com）
// 功能: 智能阻抗控制用机器人运动学工具
#pragma once
#include <Eigen/Dense>

// === 你的机器人运动学接口（占位，保证可编译）===
// 请将下列函数替换为你的 6 轴机械臂 FK/Jacobian 实现。
struct RobotKinematics {
  // 前向运动学：输入 q[6]，输出末端 R,p
  void forwardKinematics(const Eigen::Matrix<double,6,1>& q,
                         Eigen::Matrix3d& R, Eigen::Vector3d& p) const {
    (void)q;
    R = Eigen::Matrix3d::Identity();
    p = Eigen::Vector3d::Zero();
  }
  // 空间雅可比（与 twist 坐标一致；此处返回单位阵以保证编译通过）
  Eigen::Matrix<double,6,6> spatialJacobian(const Eigen::Matrix<double,6,1>& q) const {
    (void)q;
    Eigen::Matrix<double,6,6> J; J.setIdentity(); return J;
  }
};
