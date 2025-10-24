// 作者: hll（联系: 1757853547@qq.com）
// 功能: 时间参数化（在线 TOTG 风格）节点
#pragma once
#include <rclcpp/rclcpp.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <Eigen/Dense>
#include <algorithm>

namespace tp {

struct Params {
  double dt{0.005};
  int dof{6};
  std::vector<std::string> names;
  std::vector<double> vmax, amax, jmax;
};

class Node : public rclcpp::Node {
public:
  Node(): rclcpp::Node("time_parameterizer"){
    this->declare_parameter("dt", P.dt);
    this->declare_parameter("dof", P.dof);
    this->declare_parameter("joint_names", std::vector<std::string>{});
    this->declare_parameter("vel_limit", std::vector<double>{1.5});
    this->declare_parameter("acc_limit", std::vector<double>{3.0});
    this->declare_parameter("jerk_limit", std::vector<double>{20.0});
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
    P.jmax = this->get_parameter("jerk_limit").as_double_array();
    pad(P.vmax,1.5); pad(P.amax,3.0); pad(P.jmax,20.0);
    if (P.names.empty()){ P.names.resize(P.dof); for (int i=0;i<P.dof;++i) P.names[i]="joint"+std::to_string(i+1); }

    sub_path = this->create_subscription<trajectory_msgs::msg::JointTrajectory>("~path", 10,
      std::bind(&Node::on_path, this, std::placeholders::_1));
    pub_traj = this->create_publisher<trajectory_msgs::msg::JointTrajectory>("trajectory", 10);
    RCLCPP_INFO(get_logger(), "time_parameterizer ready. dof=%d", P.dof);
  }

private:
  Params P;
  rclcpp::Subscription<trajectory_msgs::msg::JointTrajectory>::SharedPtr sub_path;
  rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr pub_traj;

  void on_path(const trajectory_msgs::msg::JointTrajectory::SharedPtr msg){
    if (msg->points.size()<2){ RCLCPP_WARN(get_logger(), "path too short"); return; }
    size_t N = msg->points.size();
    if (msg->joint_names.size()==P.names.size()) ; else RCLCPP_WARN(get_logger(),"joint_names mismatch, using param names");

    // 轨迹点转换为关节位置矩阵
    Eigen::MatrixXd Q(N, P.dof);
    for (size_t k=0;k<N; ++k){
      for (int i=0;i<P.dof; ++i){
        double q = (i< (int)msg->points[k].positions.size()) ? msg->points[k].positions[i] : 0.0;
        Q(k,i)=q;
      }
    }
    // 读取速度/加速度约束
    Eigen::VectorXd vmax = Eigen::Map<Eigen::VectorXd>(P.vmax.data(), P.dof);
    Eigen::VectorXd amax = Eigen::Map<Eigen::VectorXd>(P.amax.data(), P.dof);

    // 前向遍历：限制中间点的最大速度
    std::vector<Eigen::VectorXd> v(N, Eigen::VectorXd::Zero(P.dof));
    v[0].setZero(); v[N-1].setZero();
    for (size_t k=1;k<N-1; ++k){
      for (int i=0;i<P.dof; ++i){
        double dq1 = Q(k,i)-Q(k-1,i);
        double dq2 = Q(k+1,i)-Q(k,i);
        double ds = std::max(1e-9, std::abs(dq1));
        // 依据加速度限制保证下一段能刹停
        double vlim = std::sqrt(std::max(0.0, 2*amax(i)*std::abs(dq2)));
        v[k](i) = std::min(vmax(i), vlim);
      }
    }
    // 反向遍历：满足减速约束
    for (int k=(int)N-2; k>=1; --k){
      for (int i=0;i<P.dof; ++i){
        double dq = Q(k+1,i)-Q(k,i);
        double vprev = v[k+1](i);
        double vlim = std::sqrt(std::max(0.0, vprev*vprev + 2*(-amax(i))*std::abs(dq))); // 计算可行减速速度
        v[k](i) = std::min(v[k](i), std::max(0.0, vlim));
      }
    }
    // 按每段梯形速度曲线分配时间（使用 vk、vk+1 与 amax）
    trajectory_msgs::msg::JointTrajectory out;
    out.joint_names = P.names;
    double t=0.0;
    for (size_t k=0;k<N; ++k){
      trajectory_msgs::msg::JointTrajectoryPoint pt;
      pt.positions.resize(P.dof);
      pt.velocities.resize(P.dof);
      pt.accelerations.resize(P.dof);
      for (int i=0;i<P.dof; ++i){
        pt.positions[i]=Q(k,i);
        pt.velocities[i]=v[k](i);
        pt.accelerations[i]=0.0;
      }
      pt.time_from_start = rclcpp::Duration::from_seconds(t);
      out.points.push_back(pt);
      if (k+1<N){
        double dt_seg = 0.0;
        for (int i=0;i<P.dof; ++i){
          double dq = std::abs(Q(k+1,i)-Q(k,i));
          double vi = v[k](i), vf = v[k+1](i), a = amax(i);
          double tseg = std::max({1e-6, (2*dq)/(std::max(1e-9,vi+vf))});
          dt_seg = std::max(dt_seg, tseg); // 同步各关节所需时间
        }
        t += dt_seg;
      }
    }
    pub_traj->publish(out);
    RCLCPP_INFO(get_logger(), "Published time-parameterized path with %zu waypoints, T=%.3f s", N, t);
  }
};

} // 命名空间 tp 结束
