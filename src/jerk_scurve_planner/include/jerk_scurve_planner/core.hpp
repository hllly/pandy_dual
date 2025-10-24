// 作者: hll（联系: 1757853547@qq.com）
// 功能: 最小加加速度/速度 S 曲线轨迹规划节点
#pragma once
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>
#include <Eigen/Dense>
#include <algorithm>

namespace jsk {

struct Params {
  double dt{0.005};
  int dof{6};
  std::vector<std::string> names;
  std::vector<double> vel, acc, jerk;
  double polyT{3.0};
};

class Node : public rclcpp::Node {
public:
  Node(): rclcpp::Node("jerk_scurve_planner"){
    // 读取轨迹规划相关参数
    this->declare_parameter("dt", P.dt);
    this->declare_parameter("dof", P.dof);
    this->declare_parameter("joint_names", std::vector<std::string>{});
    this->declare_parameter("vel_limit", std::vector<double>{1.5});
    this->declare_parameter("acc_limit", std::vector<double>{3.0});
    this->declare_parameter("jerk_limit", std::vector<double>{20.0});
    this->declare_parameter("poly_duration", P.polyT);
    this->get_parameter("dt", P.dt);
    this->get_parameter("dof", P.dof);
    P.names = this->get_parameter("joint_names").as_string_array();
    auto pad=[&](std::vector<double>& v, double d){
      if (v.empty()) v.resize(P.dof, d);
      if (v.size()==1) v=std::vector<double>(P.dof, v[0]);
      if ((int)v.size()!=P.dof) v.resize(P.dof, v.back());
    };
    P.vel = this->get_parameter("vel_limit").as_double_array();
    P.acc = this->get_parameter("acc_limit").as_double_array();
    P.jerk= this->get_parameter("jerk_limit").as_double_array();
    pad(P.vel,1.5); pad(P.acc,3.0); pad(P.jerk,20.0);
    this->get_parameter("poly_duration", P.polyT);
    if (P.names.empty()){ P.names.resize(P.dof); for (int i=0;i<P.dof;++i) P.names[i]="joint"+std::to_string(i+1); }

    // 订阅当前关节状态与目标，发布生成的轨迹
    sub_js = this->create_subscription<sensor_msgs::msg::JointState>("/joint_states", 10,
      std::bind(&Node::on_js, this, std::placeholders::_1));
    sub_goal = this->create_subscription<std_msgs::msg::Float64MultiArray>("~goal", 10,
      std::bind(&Node::on_goal, this, std::placeholders::_1));
    pub_traj = this->create_publisher<trajectory_msgs::msg::JointTrajectory>("trajectory", 10);
    srv_mj = this->create_service<std_srvs::srv::Trigger>("~mode_minjerk",
      [this](auto, auto res){ mode_scurve=false; res->success=true; res->message="mode=minjerk"; });
    srv_sc = this->create_service<std_srvs::srv::Trigger>("~mode_scurve",
      [this](auto, auto res){ mode_scurve=true; res->success=true; res->message="mode=scurve"; });
    RCLCPP_INFO(get_logger(), "jerk_scurve_planner ready. dof=%d", P.dof);
  }

private:
  Params P;
  std::vector<double> qcur;
  bool have_js{false};
  bool mode_scurve{false};

  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub_js;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr sub_goal;
  rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr pub_traj;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_mj, srv_sc;

  void on_js(const sensor_msgs::msg::JointState::SharedPtr msg){
    // 记录最新关节位置，支持名字映射
    if (msg->position.empty()) return;
    if (qcur.size()!= (size_t)P.dof) qcur.assign(P.dof,0.0);
    // 若提供名称则按名称映射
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

  void on_goal(const std_msgs::msg::Float64MultiArray::SharedPtr msg){
    // 根据模式生成最小 jerk 多项式或简易 S 曲线
    if (!have_js){ RCLCPP_WARN(get_logger(),"No joint_states yet."); return; }
    if ((int)msg->data.size()!=P.dof){ RCLCPP_WARN(get_logger(),"goal size!=dof"); return; }
    std::vector<double> qgoal = msg->data;
    trajectory_msgs::msg::JointTrajectory traj;
    traj.joint_names = P.names;
    if (!mode_scurve){
      // 固定时间内的最小加加速度五次多项式
      double T = P.polyT;
      int N = std::max(2, (int)std::ceil(T / P.dt));
      traj.points.resize(N);
      for (int k=0;k<N; ++k){
        double t = (double)k/(N-1) * T;
        double s = t/T;
        double s3 = s*s*s, s4 = s3*s, s5 = s4*s;
        double h = 10*s3 - 15*s4 + 6*s5;
        double hd = (30*s*s - 60*s3 + 30*s4)/T;
        double hdd= (60*s - 180*s*s + 120*s3)/(T*T);
        trajectory_msgs::msg::JointTrajectoryPoint pt;
        pt.positions.resize(P.dof); pt.velocities.resize(P.dof); pt.accelerations.resize(P.dof);
        for (int i=0;i<P.dof; ++i){
          double dq = qgoal[i] - qcur[i];
          pt.positions[i] = qcur[i] + h*dq;
          pt.velocities[i] = hd*dq;
          pt.accelerations[i] = hdd*dq;
        }
        pt.time_from_start = rclcpp::Duration::from_seconds(t);
        traj.points[k]=pt;
      }
      pub_traj->publish(traj);
      RCLCPP_INFO(get_logger(), "Published minimum-jerk trajectory T=%.3f s", T);
    } else {
      // 简化的 S 曲线积分：按每个关节的 jerk/acc/vel 限制同步生成
      struct Profile{ std::vector<double> p,v,a; double T{0}; };
      std::vector<Profile> profs(P.dof);
      int Nmax=0;
      for (int i=0;i<P.dof; ++i){
        double q0=qcur[i], q1=qgoal[i];
        double dir = (q1>=q0)? 1.0 : -1.0;
        double vmax=P.vel[i]*dir, amax=P.acc[i]*dir, jmax=P.jerk[i]*dir;
        double dt=P.dt;
        double q=q0, v=0, a=0;
        std::vector<double> p,vv,aa;
        // 采用 bang-bang jerk 积分逼近目标，再按启发式条件减速停止
        int iter=0, iter_max=20000;
        while (iter<iter_max){
          double rem = (q1 - q);
          // 在当前速度和加速度限制下粗略估算刹车距离
          double sgn = (rem*dir>0)? 1.0 : -1.0;
          double j = jmax*sgn;
          // 对加速度与速度进行饱和处理
          a += j*dt;
          if (std::fabs(a) > std::fabs(amax)) a = amax;
          v += a*dt; 
          if (std::fabs(v) > std::fabs(vmax)) v = vmax;
          q += v*dt;
          p.push_back(q); vv.push_back(v); aa.push_back(a);
          iter++;
          if (std::fabs(q1-q) < 1e-4 && std::fabs(v) < 1e-3 && std::fabs(a) < 1e-2) break;
        }
        profs[i].p=p; profs[i].v=vv; profs[i].a=aa; profs[i].T=iter*dt; 
        Nmax = std::max(Nmax, (int)p.size());
      }
      // 构造统一的时间轴
      traj.points.resize(Nmax);
      for (int k=0;k<Nmax; ++k){
        trajectory_msgs::msg::JointTrajectoryPoint pt;
        pt.positions.resize(P.dof); pt.velocities.resize(P.dof); pt.accelerations.resize(P.dof);
        for (int i=0;i<P.dof; ++i){
          int idx = std::min(k, (int)profs[i].p.size()-1);
          pt.positions[i]=profs[i].p[idx];
          pt.velocities[i]=profs[i].v[idx];
          pt.accelerations[i]=profs[i].a[idx];
        }
        pt.time_from_start = rclcpp::Duration::from_seconds(k*P.dt);
        traj.points[k]=pt;
      }
      pub_traj->publish(traj);
      RCLCPP_INFO(get_logger(), "Published S-curve-like trajectory steps=%d", Nmax);
    }
  }
};

} // 命名空间 jsk 结束
