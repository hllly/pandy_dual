// 作者: hll（联系: 1757853547@qq.com）
// 功能: CHOMP 约束规划节点的参数管理与轨迹生成逻辑
#pragma once
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>
#include <Eigen/Dense>
#include <algorithm>

namespace chmp {

struct Obstacle { double x,y,z,r; int link_index; };

struct Params {
  double dt{0.01};
  int dof{6};
  int N{100};
  int iters{200};
  double step{0.1};
  double ws{10.0}, wo{50.0};
  std::vector<std::string> names;
  std::vector<double> vmax, amax;
  std::vector<Obstacle> obs;
};

// CHOMP 节点，根据目标关节状态进行约束轨迹优化
class Node : public rclcpp::Node {
public:
  Node(): rclcpp::Node("chomp_constrained_planner"){
    // 读取优化相关参数与约束
    this->declare_parameter("dt", P.dt);
    this->declare_parameter("dof", P.dof);
    this->declare_parameter("num_waypoints", P.N);
    this->declare_parameter("iters", P.iters);
    this->declare_parameter("step", P.step);
    this->declare_parameter("smooth_weight", P.ws);
    this->declare_parameter("obs_weight", P.wo);
    this->declare_parameter("joint_names", std::vector<std::string>{});
    this->declare_parameter("vel_limit", std::vector<double>{1.5});
    this->declare_parameter("acc_limit", std::vector<double>{3.0});
    this->declare_parameter("obstacles", std::vector<double>{});
    this->get_parameter("dt", P.dt);
    this->get_parameter("dof", P.dof);
    this->get_parameter("num_waypoints", P.N);
    this->get_parameter("iters", P.iters);
    this->get_parameter("step", P.step);
    this->get_parameter("smooth_weight", P.ws);
    this->get_parameter("obs_weight", P.wo);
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

    // 障碍物参数按 [x,y,z,r,link_index] 格式展开
    auto flat = this->get_parameter("obstacles").as_double_array();
    for (size_t k=0; k+4<flat.size(); k+=5){
      Obstacle o; o.x=flat[k]; o.y=flat[k+1]; o.z=flat[k+2]; o.r=flat[k+3]; o.link_index=(int)flat[k+4];
      P.obs.push_back(o);
    }

    // 订阅关节状态与目标信息
    sub_js = this->create_subscription<sensor_msgs::msg::JointState>("/joint_states", 10,
      std::bind(&Node::on_js, this, std::placeholders::_1));
    sub_goal = this->create_subscription<std_msgs::msg::Float64MultiArray>("~goal", 10,
      std::bind(&Node::on_goal, this, std::placeholders::_1));
    srv_plan = this->create_service<std_srvs::srv::Trigger>("~plan",
      std::bind(&Node::on_plan, this, std::placeholders::_1, std::placeholders::_2));
    pub_traj = this->create_publisher<trajectory_msgs::msg::JointTrajectory>("trajectory", 10);
    RCLCPP_INFO(get_logger(), "chomp_constrained_planner ready. dof=%d", P.dof);
  }

private:
  Params P;
  std::vector<double> qcur, qgoal;
  bool have_js{false}, have_goal{false};
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub_js;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr sub_goal;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_plan;
  rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr pub_traj;

  void on_js(const sensor_msgs::msg::JointState::SharedPtr msg){
    if (msg->position.empty()) return;
    if (qcur.size()!= (size_t)P.dof) qcur.assign(P.dof,0.0);
    for (int i=0;i<P.dof && i<(int)msg->position.size(); ++i) qcur[i]=msg->position[i];
    have_js = true;
  }
  void on_goal(const std_msgs::msg::Float64MultiArray::SharedPtr msg){
    if ((int)msg->data.size()!=P.dof){ RCLCPP_WARN(get_logger(),"goal size!=dof"); return; }
    qgoal = msg->data; have_goal = true;
  }

  void on_plan(const std::shared_ptr<std_srvs::srv::Trigger::Request>,
               std::shared_ptr<std_srvs::srv::Trigger::Response> res){
    // 启动 CHOMP 迭代求解，生成满足约束的轨迹
    if (!have_js || !have_goal){ res->success=false; res->message="need joint_states and goal"; return; }
    // 初始轨迹：关节空间线性插值
    Eigen::MatrixXd Q(P.N, P.dof);
    for (int k=0;k<P.N; ++k){
      double s = (double)k/(P.N-1);
      for (int i=0;i<P.dof; ++i){
        Q(k,i) = (1-s)*qcur[i] + s*qgoal[i];
      }
    }
    // 预计算二阶差分矩阵，量化轨迹平滑项
    Eigen::MatrixXd A = Eigen::MatrixXd::Zero(P.N, P.N);
    for (int k=1;k<P.N-1; ++k){
      A(k,k-1)=1; A(k,k)=-2; A(k,k+1)=1;
    }
    // 梯度下降优化轨迹
    for (int it=0; it<P.iters; ++it){
      Eigen::MatrixXd grad = P.ws * (A.transpose()*A) * Q; // smoothness gradient
      // obstacle pseudo gradient: use simple repulsive cost on chosen link index positions
      for (auto &o : P.obs){
        int idx = o.link_index; if (idx<0) idx=P.dof-1; if (idx>=P.dof) idx=P.dof-1;
        for (int k=1;k<P.N-1; ++k){
          // 使用单关节位置作为代理，添加简单的障碍距离代价
          double x = Q(k, idx);
          double d = std::sqrt( (x - o.x)*(x - o.x) + (o.y)*(o.y) + (o.z)*(o.z) );
          if (d < o.r){
            double g = P.wo * (1.0/d - 1.0/o.r) * ( (x - o.x) / (d*d) );
            grad(k, idx) += g;
          }
        }
      }
      // 保持首尾点固定，仅更新内部节点
      Q.block(1,0,P.N-2,P.dof) -= P.step * grad.block(1,0,P.N-2,P.dof); // keep endpoints fixed
    }
    // 根据速度上限重新分配时间戳
    trajectory_msgs::msg::JointTrajectory traj; traj.joint_names = P.names;
    double t=0.0;
    for (int k=0;k<P.N; ++k){
      trajectory_msgs::msg::JointTrajectoryPoint pt;
      pt.positions.resize(P.dof);
      for (int i=0;i<P.dof; ++i){ pt.positions[i]=Q(k,i); }
      pt.time_from_start = rclcpp::Duration::from_seconds(t);
      traj.points.push_back(pt);
      if (k+1<P.N){
        double dt_seg=0.0;
        for (int i=0;i<P.dof; ++i){
          double dq = std::abs(Q(k+1,i)-Q(k,i));
          double t_i = dq / std::max(1e-6, P.vmax[i]);
          dt_seg = std::max(dt_seg, t_i);
        }
        t += dt_seg;
      }
    }
    pub_traj->publish(traj);
    res->success=true; res->message="planned";
    RCLCPP_INFO(get_logger(),"CHOMP published trajectory with %d waypoints, T=%.3f s", P.N, t);
  }
};

} // 命名空间 chmp 结束
