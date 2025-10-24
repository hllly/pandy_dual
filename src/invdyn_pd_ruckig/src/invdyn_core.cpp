// 作者: hll（联系: 1757853547@qq.com）
// 功能: 逆动力学 + PD + Ruckig 内核实现
#include "invdyn_pd_ruckig/invdyn_core.hpp"
#include <urdf_parser/urdf_parser.h>

namespace invdynpd {

bool InvDynCore::init_from_urdf(const std::string& urdf_xml, const std::string& base, const std::string& tip, double dt){
  dt_ = dt;
  if (urdf_xml.empty()) return false;
  if (!kdl_parser::treeFromString(urdf_xml, tree_)) return false;
  if (!tree_.getChain(base, tip, chain_)) return false;
  build_joint_mapping();
  dof_ = chain_.getNrOfJoints();
  M_.resize(dof_); C_.resize(dof_); G_.resize(dof_); q_.resize(dof_); dq_.resize(dof_); ddq_cmd_.resize(dof_);
  auto gravity = KDL::Vector(0,0,-9.81);
  dyn_ = std::make_unique<KDL::ChainDynParam>(chain_, gravity);
  otg_ = std::make_unique<ruckig::Ruckig<ruckig::DynamicDOFs>>(dof_, dt_);
  rin_ = ruckig::InputParameter<ruckig::DynamicDOFs>(dof_);
  rout_ = ruckig::OutputParameter<ruckig::DynamicDOFs>(dof_);
  rin_.current_position.resize(dof_);
  rin_.current_velocity.resize(dof_);
  rin_.current_acceleration.resize(dof_);
  rin_.target_position.resize(dof_);
  rin_.target_velocity.resize(dof_);
  rin_.target_acceleration.resize(dof_);
  return true;
}

void InvDynCore::build_joint_mapping(){
  joint_names_.clear(); name_to_idx_.clear();
  int idx=0;
  for (unsigned int i=0; i<chain_.getNrOfSegments(); ++i){
    const auto& j = chain_.getSegment(i).getJoint();
    if (j.getType()!=KDL::Joint::None){
      joint_names_.push_back(j.getName());
      name_to_idx_[j.getName()] = idx++;
    }
  }
}

void InvDynCore::set_pid(const std::vector<double>& kp, const std::vector<double>& kd){ kp_ = kp; kd_ = kd; }
void InvDynCore::set_limits(const Limits& lim){ limits_ = lim; rin_.max_velocity = lim.vmax; rin_.max_acceleration = lim.amax; rin_.max_jerk = lim.jmax; }
void InvDynCore::set_torque_limit(const std::vector<double>& lim){ torque_limit_ = lim; }

void InvDynCore::set_state(const std::vector<double>& q, const std::vector<double>& dq){
  for (size_t i=0;i<dof_;++i){ q_(i)=q[i]; dq_(i)=dq[i]; }
  has_state_ = true;
}

void InvDynCore::set_waypoints(const std::vector<Waypoint>& wps){
  traj_.set(wps); has_goal_ = !traj_.empty(); goal_finished_ = false; estop_on_ = false;
  if (const auto* w = traj_.current()){
    q_goal_ = w->q; dq_goal_ = w->dq; ddq_goal_ = w->ddq;
  }
}

void InvDynCore::clear_waypoints(){ traj_.clear(); has_goal_ = false; }

void InvDynCore::estop(){
  // 把当前状态作为新的目标，并且速度/加速度归零，实现“Ruckig 制动”
  q_goal_.assign(dof_, 0.0);
  dq_goal_.assign(dof_, 0.0);
  ddq_goal_.assign(dof_, 0.0);
  for (size_t i=0;i<dof_;++i){
    q_goal_[i] = q_(i);
  }
  has_goal_ = true;
  estop_on_ = true;
}

void InvDynCore::resume(){
  estop_on_ = false;
  // 保持现有轨迹队列，如已空则认为完成
  has_goal_ = !traj_.empty();
}

std::vector<double> InvDynCore::step(){
  std::vector<double> tau(dof_, 0.0);
  if (!has_state_ || !has_goal_) return tau;

  // 准备 Ruckig 输入
  rin_.current_position.assign(dof_, 0.0);
  rin_.current_velocity.assign(dof_, 0.0);
  rin_.current_acceleration.assign(dof_, 0.0);
  for (size_t i=0;i<dof_;++i){
    rin_.current_position[i] = q_(i);
    rin_.current_velocity[i] = dq_(i);
  }
  rin_.target_position = q_goal_;
  rin_.target_velocity = dq_goal_;
  rin_.target_acceleration = ddq_goal_;

  const auto res = otg_->update(rin_, rout_);
  if (res != ruckig::Result::Working && res != ruckig::Result::Finished){
    // 失败时输出零力矩
    return std::vector<double>(dof_, 0.0);
  }

  // PD + 前馈加速度
  for (size_t i=0;i<dof_;++i){
    const double qd=rout_.new_position[i], vd=rout_.new_velocity[i], ad=rout_.new_acceleration[i];
    const double e = qd - q_(i);
    const double ed= vd - dq_(i);
    ddq_cmd_(i) = ad + (i<kp_.size()?kp_[i]:0.0)*e + (i<kd_.size()?kd_[i]:0.0)*ed;
  }

  dyn_->JntToMass(q_, M_);
  dyn_->JntToCoriolis(q_, dq_, C_);
  dyn_->JntToGravity(q_, G_);
  for (size_t r=0;r<dof_;++r){
    double mddq=0.0;
    for (size_t c=0;c<dof_;++c) mddq += M_(r,c)*ddq_cmd_(c);
    double t = mddq + C_(r) + G_(r);
    double lim = (r<torque_limit_.size()? std::abs(torque_limit_[r]) : 1e9);
    tau[r] = clamp(t, -lim, lim);
  }

  // 轨迹管理
  if (res == ruckig::Result::Finished){
    if (!estop_on_ && !traj_.empty()){
      traj_.next();
      if (const auto* w = traj_.current()){
        q_goal_ = w->q; dq_goal_ = w->dq; ddq_goal_ = w->ddq;
      }else{
        goal_finished_ = true;
        has_goal_ = false;
      }
    }else{
      // e-stop 完成制动
      goal_finished_ = true;
      has_goal_ = !traj_.empty() && !estop_on_;
    }
  }

  // 把本次输出状态反馈给 Ruckig
  rout_.pass_to_input(rin_);
  return tau;
}

} // 命名空间 invdynpd 结束
