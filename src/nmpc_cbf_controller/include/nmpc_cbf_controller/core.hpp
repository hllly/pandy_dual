// 作者: hll（联系: 1757853547@qq.com）
// 功能: 定义 NMPC+CBF 控制器的数据结构、求解器与核心逻辑接口
#pragma once
#include <vector>
#include <string>
#include <optional>
#include <Eigen/Dense>
#include <kdl/tree.hpp>
#include <kdl/chain.hpp>
#include <kdl/chainjnttojacsolver.hpp>
#include <kdl_parser/kdl_parser.hpp>

namespace nmpc {

// 代价权重配置，针对状态、终端状态与控制输入设置对角权重
struct Weights {
  std::vector<double> q;   // 状态权重（对角形式）
  std::vector<double> qf;  // 终端状态权重
  std::vector<double> r;   // 控制输入权重（对角形式）
};

// 约束上下限，包含软关节范围和硬速度限制
struct Limits {
  std::vector<double> q_min, q_max; // 关节软限位（用于 CBF）
  std::vector<double> u_min, u_max; // 关节速度硬限幅
};

// 控制器整体参数，包括时域、CBF 系数、姿态控制增益等
struct Config {
  int horizon_N{20};
  double dt{0.01};
  Weights w;
  Limits lim;
  double cbf_alpha{5.0};  // 关节限位 CBF 的 class-K 系数
  bool enable_cbf{true};
  bool use_pose_target{false};
  double pose_kp_pos{2.0};
  double pose_kp_rot{1.0};
};

// 基于 KDL 的简易模型，用于求取链路的雅可比矩阵
class KDLModel {
public:
  bool init_from_urdf(const std::string& urdf_xml, const std::string& base, const std::string& tip);
  size_t dof() const { return dof_; }
  const std::vector<std::string>& joint_names() const { return joint_names_; }
  Eigen::MatrixXd jacobian(const std::vector<double>& q);
private:
  KDL::Tree tree_;
  KDL::Chain chain_;
  std::unique_ptr<KDL::ChainJntToJacSolver> jac_;
  size_t dof_{0};
  std::vector<std::string> joint_names_;
};

// 针对积分器模型 x_{k+1}=x_k + dt·u_k 的有限时域 LQR（作为 NMPC 近似）
class LQR {
public:
  void configure(int n, int N, double dt, const Weights& w);
  // 根据当前状态与恒定参考，返回首个控制输入 u0
  Eigen::VectorXd compute_u(const Eigen::VectorXd& x, const Eigen::VectorXd& x_ref);
private:
  int n_{0}, N_{0};
  double dt_{0.01};
  Eigen::MatrixXd A_, B_;
  Eigen::VectorXd q_diag_, qf_diag_, r_diag_;
};

// CBF 安全投影器，用于将名义控制投影到约束可行域
class CBFProjector {
public:
  void configure(double alpha, const Limits& lim);
  // 输入名义控制，输出满足 CBF 和速度限制的控制量
  Eigen::VectorXd project(const Eigen::VectorXd& u_nom, const Eigen::VectorXd& q);
private:
  double alpha_{5.0};
  Limits lim_;
  // 循环投影算法，实现对半空间 A·u ≥ b 及盒约束的交替投影
  Eigen::VectorXd project_halfspaces(const Eigen::VectorXd& u,
                                     const std::vector<Eigen::VectorXd>& A,
                                     const std::vector<double>& b,
                                     const Eigen::VectorXd& umin,
                                     const Eigen::VectorXd& umax,
                                     int iters=20);
};

// 控制器核心，封装目标设置、步进更新与辅助求解
class Controller {
public:
  bool init_from_urdf(const std::string& urdf_xml, const std::string& base, const std::string& tip, const Config& cfg);
  void set_target_joints(const std::vector<double>& q_des){ q_des_ = q_des; cfg_.use_pose_target=false; }
  void set_target_pose(const Eigen::Vector3d& pos_des, const Eigen::Vector3d& w_des){ pos_des_ = pos_des; w_des_ = w_des; cfg_.use_pose_target=true; }
  std::vector<double> step(const std::vector<double>& q, const std::vector<double>& dq);
  size_t dof() const { return dof_; }
  const std::vector<std::string>& joint_names() const { return model_.joint_names(); }
private:
  KDLModel model_;
  size_t dof_{0};
  Config cfg_;
  LQR lqr_;
  CBFProjector cbf_;

  std::vector<double> q_des_; // 关节空间目标
  Eigen::Vector3d pos_des_{0,0,0};
  Eigen::Vector3d w_des_{0,0,0}; // 期望角轴向量（以基座为参考）

  Eigen::VectorXd vec(const std::vector<double>& v) const;
  std::vector<double> vec(const Eigen::VectorXd& v) const;

  // 根据姿态误差构造关节空间期望点（近似解析速度法）
  Eigen::VectorXd pseudo_joint_target(const std::vector<double>& q);
};

} // 命名空间 nmpc 结束
