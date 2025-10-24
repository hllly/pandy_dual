// 作者: hll（联系: 1757853547@qq.com）
// 功能: 腱张力分配器节点核心
#pragma once
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <deque>

namespace util {
inline Eigen::Matrix3d hat(const Eigen::Vector3d& w){
  Eigen::Matrix3d W;
  W <<   0, -w(2),  w(1),
       w(2),    0, -w(0),
      -w(1), w(0),    0;
  return W;
}
inline Eigen::Matrix3d expm_so3(const Eigen::Vector3d& w){
  double th = w.norm();
  if (th < 1e-9) return Eigen::Matrix3d::Identity() + hat(w);
  Eigen::Vector3d a = w / th;
  Eigen::Matrix3d A = hat(a);
  return Eigen::Matrix3d::Identity() + std::sin(th)*A + (1-std::cos(th))*(A*A);
}
inline Eigen::Vector3d log_so3(const Eigen::Matrix3d& R){
  double cos_th = (R.trace() - 1.0)*0.5;
  cos_th = std::min(1.0, std::max(-1.0, cos_th));
  double th = std::acos(cos_th);
  if (th < 1e-9) return Eigen::Vector3d::Zero();
  Eigen::Vector3d w;
  w << R(2,1) - R(1,2), R(0,2) - R(2,0), R(1,0) - R(0,1);
  w *= 0.5 / std::sin(th);
  return th * w.normalized();
}
inline geometry_msgs::msg::Pose toPoseMsg(const Eigen::Vector3d& p, const Eigen::Matrix3d& R){
  Eigen::Quaterniond q(R);
  geometry_msgs::msg::Pose pose;
  pose.position.x = p(0); pose.position.y = p(1); pose.position.z = p(2);
  pose.orientation.x = q.x(); pose.orientation.y = q.y();
  pose.orientation.z = q.z(); pose.orientation.w = q.w();
  return pose;
}
inline Eigen::Matrix<double,6,1> poseError(const Eigen::Vector3d& p, const Eigen::Matrix3d& R,
                                           const Eigen::Vector3d& pd, const Eigen::Matrix3d& Rd){
  Eigen::Matrix<double,6,1> e;
  e.head<3>() = pd - p;
  e.tail<3>() = log_so3(R.transpose()*Rd);
  return e;
}
} // 工具命名空间 util 结束

namespace tendon_tension_allocator {

struct Params {
  double dt{0.01};
  int m{4}; // 任务空间维度（如 2N 曲率或末端力）
  int n{6}; // 腱数量
  double reg{1e-3};
  double step{0.2};
  int iters{60};
  std::vector<double> tmin, tmax;
  std::vector<double> Aflat; // m×n 矩阵按行展开
};

// 基于投影梯度的腱张力分配节点
class Node : public rclcpp::Node {
public:
  Node(): rclcpp::Node("tendon_tension_allocator"){
    // 读取维度、张力上下界与正则化参数
    this->declare_parameter("dt", P.dt);
    this->declare_parameter("m", P.m);
    this->declare_parameter("n", P.n);
    this->declare_parameter("reg", P.reg);
    this->declare_parameter("step", P.step);
    this->declare_parameter("iters", P.iters);
    this->declare_parameter("tmin", std::vector<double>{5.0});
    this->declare_parameter("tmax", std::vector<double>{60.0});
    this->declare_parameter("A", std::vector<double>{}); // 按行展开的系数矩阵
    this->get_parameter("dt", P.dt);
    this->get_parameter("m", P.m);
    this->get_parameter("n", P.n);
    P.tmin = this->get_parameter("tmin").as_double_array();
    P.tmax = this->get_parameter("tmax").as_double_array();
    P.Aflat = this->get_parameter("A").as_double_array();
    P.reg = this->get_parameter("reg").as_double();
    P.step = this->get_parameter("step").as_double();
    P.iters = this->get_parameter("iters").as_int();

    auto pad=[&](std::vector<double>& v,double d,int len){
      if (v.empty()) v.resize(len,d);
      if ((int)v.size()==1) v=std::vector<double>(len, v[0]);
      if ((int)v.size()!=len) v.resize(len, v.back());
    };
    pad(P.tmin, 5.0, P.n); pad(P.tmax, 60.0, P.n);
    if ((int)P.Aflat.size()!=P.m*P.n){
      // 默认使用单位阵近似
      P.Aflat.assign(P.m*P.n, 0.0);
      int diag = std::min(P.m, P.n);
      for (int i=0;i<diag; ++i) P.Aflat[i*P.n + i]=1.0;
    }

    A = Eigen::Map<Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>>(P.Aflat.data(), P.m, P.n);
    t.assign(P.n, 10.0);
    sub_y = this->create_subscription<std_msgs::msg::Float64MultiArray>("y_des", 10, std::bind(&Node::on_y, this, std::placeholders::_1));
    pub_t = this->create_publisher<std_msgs::msg::Float64MultiArray>("tension_cmd", 10);
    timer = this->create_wall_timer(std::chrono::duration<double>(P.dt), std::bind(&Node::step, this));
    RCLCPP_INFO(get_logger(), "tendon_tension_allocator ready. m=%d n=%d", P.m, P.n);
  }

private:
  Params P;
  Eigen::MatrixXd A;
  std::vector<double> t; // 腱张力向量
  Eigen::VectorXd ydes;
  bool have_y{false};

  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr sub_y;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr pub_t;
  rclcpp::TimerBase::SharedPtr timer;

  void on_y(const std_msgs::msg::Float64MultiArray::SharedPtr msg){
    // 目标任务向量（例如末端力或曲率）
    if ((int)msg->data.size()!=P.m){ RCLCPP_WARN(get_logger(),"y_des size!=m"); return; }
    ydes = Eigen::Map<const Eigen::VectorXd>(msg->data.data(), P.m);
    have_y = true;
  }

  void step(){
    if (!have_y) return;
    // 投影梯度法求解张力，目标 J=0.5||A t - y||^2 + 0.5·reg||t||^2
    Eigen::VectorXd tv = Eigen::Map<Eigen::VectorXd>(t.data(), t.size());
    for (int it=0; it<P.iters; ++it){
      Eigen::VectorXd r = A*tv - ydes;
      Eigen::VectorXd grad = A.transpose()*r + P.reg*tv;
      tv -= P.step * grad;
      // 盒式投影保持张力上下限
      for (int i=0;i<tv.size(); ++i){
        tv(i) = std::clamp(tv(i), P.tmin[i], P.tmax[i]);
      }
    }
    // 发布张力指令
    for (int i=0;i<tv.size(); ++i) t[i]=tv(i);
    std_msgs::msg::Float64MultiArray out; out.data = t; pub_t->publish(out);
  }
};

} // 命名空间 tendon_tension_allocator 结束
