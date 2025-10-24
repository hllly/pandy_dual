// 作者: hll（联系: 1757853547@qq.com）
// 功能: 时间最优 bang-bang 轨迹规划器
#pragma once
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>
#include <Eigen/Dense>
#include <algorithm>
#include <cmath>

namespace bb {

struct Params {
  double dt{0.005};
  int dof{6};
  std::vector<std::string> names;
  std::vector<double> vmax, amax;
};

class Node : public rclcpp::Node {
public:
  Node(): rclcpp::Node("time_opt_bangbang_planner"){
    this->declare_parameter("dt", P.dt);
    this->declare_parameter("dof", P.dof);
    this->declare_parameter("joint_names", std::vector<std::string>{});
    this->declare_parameter("vel_limit", std::vector<double>{1.5});
    this->declare_parameter("acc_limit", std::vector<double>{3.0});
    this->get_parameter("dt", P.dt);
    this->get_parameter("dof", P.dof);
    P.names = this->get_parameter("joint_names").as_string_array();
    auto pad=[&](std::vector<double>& v,double d){
      if (v.empty()) v.resize(P.dof, d);
      if (v.size()==1) v=std::vector<double>(P.dof, v[0]);
      if ((int)v.size()!=P.dof) v.resize(P.dof, v.back());
    };
    P.vmax = this->get_parameter("vel_limit").as_double_array();
    P.amax = this->get_parameter("acc_limit").as_double_array();
    pad(P.vmax,1.5); pad(P.amax,3.0);
    if (P.names.empty()){ P.names.resize(P.dof); for (int i=0;i<P.dof;++i) P.names[i]="joint"+std::to_string(i+1); }

    sub_js = this->create_subscription<sensor_msgs::msg::JointState>("/joint_states", 10,
      std::bind(&Node::on_js, this, std::placeholders::_1));
    sub_goal = this->create_subscription<std_msgs::msg::Float64MultiArray>("~goal", 10,
      std::bind(&Node::on_goal, this, std::placeholders::_1));
    pub_traj = this->create_publisher<trajectory_msgs::msg::JointTrajectory>("trajectory", 10);
    RCLCPP_INFO(get_logger(), "time_opt_bangbang_planner ready. dof=%d", P.dof);
  }

private:
  Params P;
  std::vector<double> qcur;
  bool have_js{false};
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub_js;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr sub_goal;
  rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr pub_traj;

  void on_js(const sensor_msgs::msg::JointState::SharedPtr msg){
    if (msg->position.empty()) return;
    if (qcur.size()!= (size_t)P.dof) qcur.assign(P.dof,0.0);
    if (!msg->name.empty()){
      for (size_t i=0;i<msg->name.size(); ++i){
        auto it = std::find(P.names.begin(), P.names.end(), msg->name[i]);
        if (it==P.names.end()) continue;
        size_t k = std::distance(P.names.begin(), it);
        if (i<msg->position.size()) qcur[k] = msg->position[i];
      }
    } else {
      for (int i=0;i<P.dof && i<(int)msg->position.size(); ++i) qcur[i]=msg->position[i];
    }
    have_js = true;
  }

  // 生成单关节的 bang-bang 轨迹
  void profile_1d(double q0, double q1, double vmax, double amax,
                  std::vector<double>& qs, std::vector<double>& vs, std::vector<double>& as){
    double sgn = (q1>=q0)? 1.0 : -1.0;
    vmax *= sgn; amax *= sgn;
    double dq = q1-q0;
    // 判断是三角形还是梯形速度曲线
    double vpeak = std::sqrt(std::max(0.0, 2*amax*(dq)));
    bool triangular = (std::fabs(vpeak) <= std::fabs(vmax));
    double dt = P.dt;
    double q=q0, v=0, a=0;
    qs.clear(); vs.clear(); as.clear();
    if (triangular){
      // 加速后直接减速，在目标处停止
      while ( (sgn*(q1-q)) > 1e-6 ){
        // 依据剩余距离与刹车距离决定阶段
        double vabs = std::fabs(v);
        double d_brake = 0.5 * (vabs*vabs) / std::max(1e-9, std::fabs(amax));
        double d_rem = std::fabs(q1-q);
        if (d_rem > d_brake) a = amax; else a = -amax;
        v += a*dt;
        q += v*dt;
        qs.push_back(q); vs.push_back(v); as.push_back(a);
        if (std::fabs(q1-q)<1e-4 && std::fabs(v)<1e-3) break;
      }
    } else {
      // 梯形曲线：加速至 vmax、匀速段、再减速
      while ( (sgn*(q1-q)) > 1e-6 ){
        double vabs = std::fabs(v);
        double d_brake = 0.5 * (vabs*vabs - vmax*vmax) / std::max(1e-9, std::fabs(-amax));
        double d_rem = std::fabs(q1-q);
        if (vabs < std::fabs(vmax) && d_rem > d_brake) a = amax;
        else if (d_rem > 0.5*std::fabs(vmax)*dt) a = 0.0;
        else a = -amax;
        v += a*dt;
        v = std::clamp(v, -std::fabs(vmax), std::fabs(vmax));
        q += v*dt;
        qs.push_back(q); vs.push_back(v); as.push_back(a);
        if (std::fabs(q1-q)<1e-4 && std::fabs(v)<1e-3) break;
      }
    }
  }

  void on_goal(const std_msgs::msg::Float64MultiArray::SharedPtr msg){
    if (!have_js){ RCLCPP_WARN(get_logger(),"No joint_states yet."); return; }
    if ((int)msg->data.size()!=P.dof){ RCLCPP_WARN(get_logger(),"goal size!=dof"); return; }
    std::vector<std::vector<double>> Pq(P.dof), Pv(P.dof), Pa(P.dof);
    int Nmax=0;
    for (int i=0;i<P.dof; ++i){
      profile_1d(qcur[i], msg->data[i], P.vmax[i], P.amax[i], Pq[i], Pv[i], Pa[i]);
      Nmax = std::max(Nmax, (int)Pq[i].size());
    }
    trajectory_msgs::msg::JointTrajectory traj; traj.joint_names = P.names;
    traj.points.resize(Nmax);
    for (int k=0;k<Nmax; ++k){
      trajectory_msgs::msg::JointTrajectoryPoint pt;
      pt.positions.resize(P.dof); pt.velocities.resize(P.dof); pt.accelerations.resize(P.dof);
      for (int i=0;i<P.dof; ++i){
        int idx = std::min(k, (int)Pq[i].size()-1);
        pt.positions[i]=Pq[i][idx]; pt.velocities[i]=Pv[i][idx]; pt.accelerations[i]=Pa[i][idx];
      }
      pt.time_from_start = rclcpp::Duration::from_seconds(k*P.dt);
      traj.points[k]=pt;
    }
    pub_traj->publish(traj);
    RCLCPP_INFO(get_logger(),"Published time-optimal PTP trajectory steps=%d", Nmax);
  }
};

} // 命名空间 bb 结束
