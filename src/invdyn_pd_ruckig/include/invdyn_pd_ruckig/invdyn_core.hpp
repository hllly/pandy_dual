// 作者: hll（联系: 1757853547@qq.com）
// 功能: 逆动力学 + PD + Ruckig 核心模块
#pragma once
#include <vector>
#include <string>
#include <unordered_map>
#include <memory>
#include <optional>

#include <kdl/tree.hpp>
#include <kdl/chain.hpp>
#include <kdl/jntarray.hpp>
#include <kdl/chaindynparam.hpp>
#include <kdl_parser/kdl_parser.hpp>

#include <ruckig/ruckig.hpp>

namespace invdynpd {

struct Limits { std::vector<double> vmax, amax, jmax; };

struct Waypoint {
  std::vector<double> q, dq, ddq;
};

// 多段轨迹缓冲区，用于顺序喂给 Ruckig
class TrajectoryQueue {
public:
  void clear() { queue_.clear(); idx_ = 0; }
  void set(const std::vector<Waypoint>& wps) { queue_ = wps; idx_ = 0; }
  bool empty() const { return queue_.empty() || idx_ >= queue_.size(); }
  const Waypoint* current() const {
    if (empty()) return nullptr;
    return &queue_[idx_];
  }
  void next() { if (!empty()) ++idx_; }
private:
  std::vector<Waypoint> queue_;
  size_t idx_{0};
};

// 可复用的逆动力学 + PD + Ruckig 内核（节点与插件共享）
class InvDynCore {
public:
  bool init_from_urdf(const std::string& urdf_xml, const std::string& base, const std::string& tip, double dt);

  size_t dof() const { return dof_; }
  const std::vector<std::string>& joint_names() const { return joint_names_; }
  int name_to_index(const std::string& n) const {
    auto it = name_to_idx_.find(n); return it==name_to_idx_.end()? -1 : it->second;
  }

  // 参数
  void set_pid(const std::vector<double>& kp, const std::vector<double>& kd);
  void set_limits(const Limits& lim);
  void set_torque_limit(const std::vector<double>& lim);

  // 运行态
  void set_state(const std::vector<double>& q, const std::vector<double>& dq);
  void set_waypoints(const std::vector<Waypoint>& wps); // 多段轨迹
  void clear_waypoints();

  // 急停：生成制动目标。resume() 继续使用最后目标。
  void estop();
  void resume();

  // 单步更新：返回 effort 指令
  std::vector<double> step();

  bool goal_finished() const { return goal_finished_; }
  bool active() const { return has_state_ && has_goal_; }

private:
  // 模型
  KDL::Tree tree_;
  KDL::Chain chain_;
  std::vector<std::string> joint_names_;
  std::unordered_map<std::string,int> name_to_idx_;
  std::unique_ptr<KDL::ChainDynParam> dyn_;
  KDL::JntSpaceInertiaMatrix M_;
  KDL::JntArray C_, G_, q_, dq_, ddq_cmd_;
  size_t dof_{0};

  // Ruckig 轨迹生成器
  double dt_{0.002};
  std::unique_ptr<ruckig::Ruckig<ruckig::DynamicDOFs>> otg_;
  ruckig::InputParameter<ruckig::DynamicDOFs> rin_;
  ruckig::OutputParameter<ruckig::DynamicDOFs> rout_;

  // 控制参数
  std::vector<double> kp_, kd_, torque_limit_;
  Limits limits_;

  // 目标与状态
  TrajectoryQueue traj_;
  std::vector<double> q_goal_, dq_goal_, ddq_goal_;
  bool has_state_{false}, has_goal_{false}, goal_finished_{false}, estop_on_{false};

  // 工具函数
  void build_joint_mapping();
  static double clamp(double v, double lo, double hi) { return std::max(lo, std::min(hi, v)); }
};

} // 命名空间 invdynpd 结束
