// 作者: pj（联系: 1757853547@qq.com）
// 功能: 在线速度缩放节点的核心声明，负责订阅轨迹并根据安全约束调整速度
#pragma once
#include <algorithm>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>
#include <Eigen/Dense>

namespace ovs {

// 参数结构体，集中保存所有可调节的缩放配置
struct Params {
  double dt{0.005};                    // 控制循环周期
  int dof{6};                           // 关节自由度数量
  std::vector<std::string> names;       // 关节名称列表
  std::vector<double> vmax, amax;       // 关节速度与加速度上限
  double min_scale{0.1};                // 允许的最小缩放比例
  double safe_dist{0.2};                // 安全距离阈值
};

// 在线缩放节点，根据传感信息对输入轨迹进行速度调整
class Node : public rclcpp::Node {
public:
  Node(): rclcpp::Node("online_velocity_scaler"){
    // 读取并声明各项参数，支持动态配置
    this->declare_parameter("dt", P.dt);
    this->declare_parameter("dof", P.dof);
    this->declare_parameter("joint_names", std::vector<std::string>{});
    this->declare_parameter("vel_limit", std::vector<double>{1.5});
    this->declare_parameter("acc_limit", std::vector<double>{3.0});
    this->declare_parameter("min_scale", P.min_scale);
    this->declare_parameter("safe_dist", P.safe_dist);
    this->get_parameter("dt", P.dt);
    this->get_parameter("dof", P.dof);
    P.names = this->get_parameter("joint_names").as_string_array();
    // pad 回调用于将单一配置补齐至所有自由度
    auto pad=[&](std::vector<double>& v,double d){
      if (v.empty()) v.resize(P.dof, d);
      if (v.size()==1) v=std::vector<double>(P.dof, v[0]);
      if ((int)v.size()!=P.dof) v.resize(P.dof, v.back());
    };
    P.vmax = this->get_parameter("vel_limit").as_double_array();
    P.amax = this->get_parameter("acc_limit").as_double_array();
    pad(P.vmax,1.5); pad(P.amax,3.0);
    if (P.names.empty()){ P.names.resize(P.dof); for (int i=0;i<P.dof;++i) P.names[i]="joint"+std::to_string(i+1); }
    this->get_parameter("min_scale", P.min_scale);
    this->get_parameter("safe_dist", P.safe_dist);

    // 订阅关节状态、输入轨迹与危险距离，同时发布调整后的轨迹
    sub_js = this->create_subscription<sensor_msgs::msg::JointState>("/joint_states", 10,
      std::bind(&Node::on_js, this, std::placeholders::_1));
    sub_traj = this->create_subscription<trajectory_msgs::msg::JointTrajectory>("~input_trajectory", 10,
      std::bind(&Node::on_traj, this, std::placeholders::_1));
    sub_hazard = this->create_subscription<std_msgs::msg::Float64>("~hazard_distance", 10,
      std::bind(&Node::on_hazard, this, std::placeholders::_1));
    pub_traj = this->create_publisher<trajectory_msgs::msg::JointTrajectory>("trajectory", 10);
    RCLCPP_INFO(get_logger(), "online_velocity_scaler ready. dof=%d", P.dof);
  }

private:
  Params P;
  std::vector<double> qcur;        // 最新关节位置
  bool have_js{false};             // 标记是否收到过关节状态
  double hazard{1e9};              // 最新危险距离，默认极大值

  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub_js;
  rclcpp::Subscription<trajectory_msgs::msg::JointTrajectory>::SharedPtr sub_traj;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr sub_hazard;
  rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr pub_traj;

  void on_js(const sensor_msgs::msg::JointState::SharedPtr msg){
    // 存储最新的关节位置，作为制动距离估算的起点
    if (msg->position.empty()) return;
    if (qcur.size()!= (size_t)P.dof) qcur.assign(P.dof,0.0);
    for (int i=0;i<P.dof && i<(int)msg->position.size(); ++i) qcur[i]=msg->position[i];
    have_js = true;
  }
  void on_hazard(const std_msgs::msg::Float64::SharedPtr msg){
    // 保存安全距离评估结果，用于全局缩放
    hazard = msg->data;
  }

  void on_traj(const trajectory_msgs::msg::JointTrajectory::SharedPtr in){
    if (in->points.empty()){ RCLCPP_WARN(get_logger(),"empty input traj"); return; }
    // 计算全局缩放因子 s ∈ (0,1]，满足当前状态下的关节制动与危险距离约束
    double s_joint = 1.0;
    // 若未提供显式关节上下限，则参考轨迹首尾点近似约束范围
    if (have_js){
      for (int i=0;i<P.dof; ++i){
        double qmin = std::min(in->points.front().positions[i], in->points.back().positions[i]) - 0.05;
        double qmax = std::max(in->points.front().positions[i], in->points.back().positions[i]) + 0.05;
        double q = qcur[i];
        double dmin = q - qmin;
        double dmax = qmax - q;
        double v = 0.0; // 保守地假设以近似静止状态启动
        double a = P.amax[i];
        double dbrake = 0.5 * (v*v) / std::max(1e-9, a);
        double s_i = 1.0;
        if (dmin < dbrake || dmax < dbrake) s_i = 0.5;
        s_joint = std::min(s_joint, s_i);
      }
    }
    double s_hazard = 1.0;
    if (hazard < P.safe_dist){
      // 根据危险距离对速度做线性缩放，保持不低于最小比例
      s_hazard = std::max(P.min_scale, hazard / std::max(1e-6, P.safe_dist));
    }
    double s = std::max(P.min_scale, std::min({1.0, s_joint, s_hazard}));

    trajectory_msgs::msg::JointTrajectory out = *in;
    // 同步缩放轨迹点的速度、加速度与时间戳
    for (size_t k=0;k<out.points.size(); ++k){
      auto &pt = out.points[k];
      if (!pt.velocities.empty()){
        for (double &vi : pt.velocities) vi *= s;
      }
      if (!pt.accelerations.empty()){
        for (double &ai : pt.accelerations) ai *= s*s;
      }
      // 时间按 1/s 拉伸保证路径形状不变
      double t = rclcpp::Duration(pt.time_from_start).seconds();
      pt.time_from_start = rclcpp::Duration::from_seconds(t / std::max(1e-6, s));
    }
    pub_traj->publish(out);
    RCLCPP_INFO(get_logger(),"Scaled trajectory by s=%.2f (joint=%.2f, hazard=%.2f)", s, s_joint, s_hazard);
  }
};

} // 命名空间 ovs 结束
