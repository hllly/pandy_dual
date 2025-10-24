// 作者: hll（联系: 1757853547@qq.com）
// 功能: 基于 Cosserat 模型的柔性体 MPC 控制核心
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
// so(3) 叉乘矩阵
inline Eigen::Matrix3d hat(const Eigen::Vector3d& w){
  Eigen::Matrix3d W;
  W <<   0, -w(2),  w(1),
       w(2),    0, -w(0),
      -w(1), w(0),    0;
  return W;
}
// so(3) 指数映射
inline Eigen::Matrix3d expm_so3(const Eigen::Vector3d& w){
  double th = w.norm();
  if (th < 1e-9) return Eigen::Matrix3d::Identity() + hat(w);
  Eigen::Vector3d a = w / th;
  Eigen::Matrix3d A = hat(a);
  return Eigen::Matrix3d::Identity() + std::sin(th)*A + (1-std::cos(th))*(A*A);
}
// so(3) 对数映射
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
// 计算末端位姿误差（位置 + 姿态）
inline Eigen::Matrix<double,6,1> poseError(const Eigen::Vector3d& p, const Eigen::Matrix3d& R,
                                           const Eigen::Vector3d& pd, const Eigen::Matrix3d& Rd){
  Eigen::Matrix<double,6,1> e;
  e.head<3>() = pd - p;
  e.tail<3>() = log_so3(R.transpose()*Rd);
  return e;
}
} // namespace util

namespace cosserat_mpc_controller {

struct Params {
  double dt{0.01};
  int seg_N{6};
  double length{0.6};          // 柔性体长度 [m]
  double kappa_limit{8.0};     // 曲率范围 [rad/m]
  double u_rate_limit{40.0};   // 曲率变化率限制 [rad/m/s]
  double lambda_reg{1e-3};     // 正则项
  double w_pos{10.0}, w_rot{5.0}; // 位置/姿态误差权重
  bool use_nonconst{true};     // 是否按分段非恒定曲率积分
  double obs_alpha{0.3};       // 曲率观测器融合系数
};

// Cosserat MPC 节点：根据末端位姿误差更新段曲率
class Node : public rclcpp::Node {
public:
  Node(): rclcpp::Node("cosserat_mpc_controller"){
    // 读取控制参数
    this->declare_parameter("dt", P.dt);
    this->declare_parameter("seg_N", P.seg_N);
    this->declare_parameter("length", P.length);
    this->declare_parameter("kappa_limit", P.kappa_limit);
    this->declare_parameter("u_rate_limit", P.u_rate_limit);
    this->declare_parameter("lambda_reg", P.lambda_reg);
    this->declare_parameter("w_pos", P.w_pos);
    this->declare_parameter("w_rot", P.w_rot);
    this->declare_parameter("use_nonconst", P.use_nonconst);
    this->declare_parameter("obs_alpha", P.obs_alpha);
    this->get_parameter("dt", P.dt);
    this->get_parameter("seg_N", P.seg_N);
    this->get_parameter("length", P.length);
    this->get_parameter("kappa_limit", P.kappa_limit);
    this->get_parameter("u_rate_limit", P.u_rate_limit);
    this->get_parameter("lambda_reg", P.lambda_reg);
    this->get_parameter("w_pos", P.w_pos);
    this->get_parameter("w_rot", P.w_rot);
    this->get_parameter("use_nonconst", P.use_nonconst);
    this->get_parameter("obs_alpha", P.obs_alpha);

    int N = P.seg_N;
    kappa = Eigen::VectorXd::Zero(2*N);
    u = Eigen::VectorXd::Zero(2*N);
    // 设置订阅/发布与定时器
    sub_target = this->create_subscription<geometry_msgs::msg::PoseStamped>("target_pose", 10, std::bind(&Node::on_target, this, std::placeholders::_1));
    sub_meas   = this->create_subscription<std_msgs::msg::Float64MultiArray>("meas_kappa", 10, std::bind(&Node::on_meas, this, std::placeholders::_1));
    pub_cmd    = this->create_publisher<std_msgs::msg::Float64MultiArray>("kappa_cmd", 10);
    pub_tip    = this->create_publisher<geometry_msgs::msg::PoseStamped>("tip_pose", 10);
    pub_shape  = this->create_publisher<geometry_msgs::msg::PoseArray>("shape", 10);
    srv_hold   = this->create_service<std_srvs::srv::Trigger>("hold_current", [this](auto, auto res){ hold_current(); res->success=true; res->message="holding current"; });
    timer = this->create_wall_timer(std::chrono::duration<double>(P.dt), std::bind(&Node::step, this));
    RCLCPP_INFO(get_logger(), "cosserat_mpc_controller ready. N=%d, L=%.3f", N, P.length);
  }

private:
  Params P;
  Eigen::VectorXd kappa; // [ky1..kyN, kz1..kzN]
  Eigen::VectorXd u;     // rate command dk/dt
  geometry_msgs::msg::PoseStamped target;
  bool have_target{false};

  // IO
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr sub_target;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr sub_meas;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr pub_cmd;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pub_tip;
  rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr pub_shape;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_hold;
  rclcpp::TimerBase::SharedPtr timer;

  void on_target(const geometry_msgs::msg::PoseStamped::SharedPtr msg){ target=*msg; have_target=true; }
  void on_meas(const std_msgs::msg::Float64MultiArray::SharedPtr msg){
    int N = P.seg_N;
    if ((int)msg->data.size()==2*N){
      Eigen::VectorXd z = Eigen::Map<const Eigen::VectorXd>(msg->data.data(), 2*N);
      kappa = (1.0-P.obs_alpha)*kappa + P.obs_alpha*z;
    }
  }

  void hold_current(){
    // 将当前末端姿态固定为目标
    Eigen::Vector3d p; Eigen::Matrix3d R; std::vector<Eigen::Isometry3d> frames;
    forward(kappa, p, R, frames);
    geometry_msgs::msg::PoseStamped msg; msg.header.frame_id="base"; msg.pose = util::toPoseMsg(p,R);
    target = msg; have_target=true;
  }

  void step(){
    // 1) Cosserat 前向积分，获取末端姿态与每段位姿
    Eigen::Vector3d p; Eigen::Matrix3d R; std::vector<Eigen::Isometry3d> frames;
    forward(kappa, p, R, frames);

    // 发布末端与形状信息
    geometry_msgs::msg::PoseStamped tip; tip.header.frame_id="base"; tip.pose = util::toPoseMsg(p,R); pub_tip->publish(tip);
    geometry_msgs::msg::PoseArray pa; pa.header.frame_id="base"; pa.poses.reserve(frames.size());
    for (auto& T: frames) pa.poses.push_back(util::toPoseMsg(T.translation(), T.linear()));
    pub_shape->publish(pa);

    if (!have_target) return;
    Eigen::Vector3d pd(target.pose.position.x, target.pose.position.y, target.pose.position.z);
    Eigen::Matrix3d Rd = Eigen::Quaterniond(target.pose.orientation.w, target.pose.orientation.x, target.pose.orientation.y, target.pose.orientation.z).normalized().toRotationMatrix();
    Eigen::Matrix<double,6,1> e = util::poseError(p,R,pd,Rd);

    // 2) 计算相对于曲率的雅可比（有限差分）
    Eigen::MatrixXd J = tip_jacobian(kappa);

    // 3) 单步 MPC：最小化线性化误差与正则项
    Eigen::Matrix<double,6,6> W = Eigen::Matrix<double,6,6>::Zero();
    W.diagonal() << P.w_pos, P.w_pos, P.w_pos, P.w_rot, P.w_rot, P.w_rot;
    Eigen::MatrixXd A = J * P.dt;
    Eigen::MatrixXd H = A.transpose() * W.transpose() * W * A + P.lambda_reg * Eigen::MatrixXd::Identity(kappa.size(), kappa.size());
    Eigen::VectorXd g = A.transpose() * W.transpose() * W * e;
    Eigen::VectorXd u_opt = - H.ldlt().solve(g);

    // 4) 限制曲率速率与曲率幅值
    for (int i=0;i<u_opt.size(); ++i){
      u_opt(i) = std::clamp(u_opt(i), -P.u_rate_limit, P.u_rate_limit);
    }
    kappa += u_opt * P.dt;
    for (int i=0;i<kappa.size(); ++i){
      kappa(i) = std::clamp(kappa(i), -P.kappa_limit, P.kappa_limit);
    }

    // 发布更新后的曲率指令
    std_msgs::msg::Float64MultiArray cmd; cmd.data.resize(kappa.size());
    for (int i=0;i<kappa.size(); ++i) cmd.data[i]=kappa(i);
    pub_cmd->publish(cmd);
  }

  void forward(const Eigen::VectorXd& kap, Eigen::Vector3d& p_out, Eigen::Matrix3d& R_out, std::vector<Eigen::Isometry3d>& frames){
    int N = P.seg_N;
    double ds = P.length / N;
    Eigen::Vector3d p = Eigen::Vector3d::Zero();
    Eigen::Matrix3d R = Eigen::Matrix3d::Identity(); // base frame: x along rod
    frames.clear();
    for (int i=0;i<N; ++i){
      double ky = kap(i);
      double kz = kap(N + i);
      Eigen::Vector3d omega(0.0, kz, -ky); // bend about y/z (sign chosen to make right-hand)
      Eigen::Matrix3d dR = util::expm_so3(omega * ds);
      // integrate position along local x
      Eigen::Vector3d ex = R.col(0);
      p += ex * ds;
      R = R * dR;
      Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
      T.linear() = R; T.translation() = p;
      frames.push_back(T);
    }
    p_out = p; R_out = R;
  }

  Eigen::MatrixXd tip_jacobian(const Eigen::VectorXd& kap){
    int N = P.seg_N;
    Eigen::MatrixXd J(6, 2*N);
    Eigen::Vector3d p0; Eigen::Matrix3d R0; std::vector<Eigen::Isometry3d> dump;
    forward(kap, p0, R0, dump);
    double eps = 1e-5;
    for (int j=0;j<2*N; ++j){
      Eigen::VectorXd k2 = kap; k2(j) += eps;
      Eigen::Vector3d p1; Eigen::Matrix3d R1;
      forward(k2, p1, R1, dump);
      Eigen::Matrix<double,6,1> de = util::poseError(p0,R0,p1,R1); // derivative of pose wrt kap
      J.col(j) = de / eps;
    }
    // J is 6 x 2N
    return J;
  }
};

} // 命名空间 cosserat_mpc_controller 结束
