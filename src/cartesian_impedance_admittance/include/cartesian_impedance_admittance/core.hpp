// 作者: hll（联系: 1757853547@qq.com）
// 功能: 提供笛卡尔阻抗/Admittance 核心算法与动力学建模
#pragma once
#include <vector>
#include <string>
#include <unordered_map>
#include <memory>
#include <optional>
#include <Eigen/Dense>

#include <kdl/tree.hpp>
#include <kdl/chain.hpp>
#include <kdl/jntarray.hpp>
#include <kdl/chainfksolverpos_recursive.hpp>
#include <kdl/chainfksolvervel_recursive.hpp>
#include <kdl/chainjnttojacsolver.hpp>
#include <kdl/chaindynparam.hpp>
#include <kdl_parser/kdl_parser.hpp>

namespace cia {

// 6 维对角结构，方便以向量形式管理系数
struct Six {
  double x{0}, y{0}, z{0}, rx{0}, ry{0}, rz{0};
  std::array<double,6> to_array() const { return {x,y,z,rx,ry,rz}; }
};

struct Limits6 {
  Six max_pos_err;     // 位置/姿态误差限值 [m, rad]
  Six max_vel;         // 速度限值 [m/s, rad/s]
  Six max_wrench;      // 末端力矩限值 [N, Nm]
  Six max_offset;      // Admittance 补偿偏移限值 [m, rad]
};

struct AdmittanceParams {
  Six mass;     // 虚拟质量
  Six damping;  // 虚拟阻尼
  Six stiffness;// 虚拟刚度（指向基准位姿）
  bool enable{true};
};

struct ImpedanceParams {
  Six stiffness; // 6 维阻抗 K
  Six damping;   // 6 维阻尼 D
  Six integral;  // 6 维积分系数 Ki
  bool enable_integral{false};
};

struct NullspaceParams {
  std::vector<double> q_des;
  double kp{0.0}, kd{0.0};
  double damping_lambda{0.01}; // 阻尼伪逆的阻尼系数
};

struct Lowpass {
  // 一阶低通滤波：y += α(x - y)
  Six state{};
  double tau{0.02}; // 时间常数 s
  void reset(){ state = Six{}; }
};

// 核心类：统一管理阻抗/Admittance 计算并输出关节力矩
class Core {
public:
  bool init_from_urdf(const std::string& urdf_xml,
                      const std::string& base,
                      const std::string& tip,
                      double dt);

  size_t dof() const { return dof_; }
  const std::vector<std::string>& joint_names() const { return joint_names_; }
  int name_to_index(const std::string& n) const {
    auto it = name_to_idx_.find(n); return it==name_to_idx_.end()? -1 : it->second;
  }

  // Parameters
  void set_impedance(const ImpedanceParams& p){ imp_ = p; }
  void set_admittance(const AdmittanceParams& p){ adm_ = p; }
  void set_nullspace(const NullspaceParams& p){ ns_ = p; }
  void set_limits(const Limits6& lim){ lims_ = lim; }
  void set_torque_limit(double lim){ tau_limit_ = lim; }

  // State
  void set_state(const std::vector<double>& q, const std::vector<double>& dq);
  void set_external_wrench(const Six& wrench);
  void set_target_pose(const KDL::Frame& pose, const Eigen::Matrix<double,6,1>& twist = Eigen::Matrix<double,6,1>::Zero());

  // emergency stop / hold
  void estop(bool on){ estop_on_ = on; }
  void hold_current_as_target();

  // Step: return tau (size = dof)
  std::vector<double> step();

  // Getters
  KDL::Frame current_pose() const { return x_now_; }
  KDL::Frame target_pose() const { return x_ref_; }
  Eigen::Matrix<double,6,1> target_twist() const { return xdot_ref_; }

private:
  // 机器人模型数据
  KDL::Tree tree_;
  KDL::Chain chain_;
  std::vector<std::string> joint_names_;
  std::unordered_map<std::string,int> name_to_idx_;
  size_t dof_{0};

  std::unique_ptr<KDL::ChainFkSolverPos_recursive> fk_pos_;
  std::unique_ptr<KDL::ChainFkSolverVel_recursive> fk_vel_;
  std::unique_ptr<KDL::ChainJntToJacSolver> jac_;
  std::unique_ptr<KDL::ChainDynParam> dyn_;

  // 动力学缓存
  KDL::JntArray q_, dq_, ddq_;
  KDL::JntSpaceInertiaMatrix M_;
  KDL::JntArray C_, G_;
  KDL::Frame x_now_;
  Eigen::Matrix<double,6,1> xdot_now_;

  // 名义参考位姿与速度
  KDL::Frame x_cmd_;                 // nominal commanded pose
  Eigen::Matrix<double,6,1> xdot_cmd_ = Eigen::Matrix<double,6,1>::Zero();

  // Admittance 内部偏移状态
  KDL::Frame x_off_;                 // offset pose (small pose around zero)
  Eigen::Matrix<double,6,1> x_off_vec_ = Eigen::Matrix<double,6,1>::Zero();
  Eigen::Matrix<double,6,1> x_off_dot_ = Eigen::Matrix<double,6,1>::Zero();

  // 有效参考：x_ref_ = x_cmd_ (+) x_off_（指数映射近似）
  KDL::Frame x_ref_;
  Eigen::Matrix<double,6,1> xdot_ref_ = Eigen::Matrix<double,6,1>::Zero();

  // 控制参数与限制
  ImpedanceParams imp_;
  AdmittanceParams adm_;
  NullspaceParams ns_;
  Limits6 lims_;
  double tau_limit_{1e9};
  double dt_{0.002};

  // 低通滤波后的外部力
  Six wrench_meas_;
  Lowpass wrench_lpf_{Six{}, 0.02};

  // 状态标记
  bool has_state_{false}, has_target_{false};
  bool estop_on_{false};

  // 内部辅助函数
  void build_joint_mapping();
  static Eigen::Matrix<double,6,1> twist_from_kdl(const KDL::Twist& t);
  static KDL::Twist twist_to_kdl(const Eigen::Matrix<double,6,1>& v);
  static Eigen::Matrix<double,6,6> diag6(const Six& s);
  static Six saturate6(const Six& x, const Six& lim);
  Six lpf_update(const Six& x);
  static KDL::Frame compose(const KDL::Frame& base, const Eigen::Matrix<double,6,1>& small); // first-order exp map
};

} // 命名空间 cia 结束
