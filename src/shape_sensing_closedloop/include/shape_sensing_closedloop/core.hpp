// 作者: hll（联系: 1757853547@qq.com）
// 功能: 形状感知闭环控制器核心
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

namespace shape_sensing_closedloop {

struct Params {
  double dt{0.01};
  int seg_N{6};
  double length{0.6};
  double alpha_fuse{0.6};   // FBG/电阻式曲率融合权重
  double beta_vision{0.2};  // 视觉末端误差对曲率修正的比例
  std::vector<double> Hflat; // (2N × M) 校准矩阵，满足 kappa = H · s
  int meas_dim{0};           // 传感维度 M
};

class Node : public rclcpp::Node {
public:
  Node(): rclcpp::Node("shape_sensing_closedloop"){
    this->declare_parameter("dt", P.dt);
    this->declare_parameter("seg_N", P.seg_N);
    this->declare_parameter("length", P.length);
    this->declare_parameter("alpha_fuse", P.alpha_fuse);
    this->declare_parameter("beta_vision", P.beta_vision);
    this->declare_parameter("H", std::vector<double>{});
    this->declare_parameter("meas_dim", P.meas_dim);
    this->get_parameter("dt", P.dt);
    this->get_parameter("seg_N", P.seg_N);
    this->get_parameter("length", P.length);
    this->get_parameter("alpha_fuse", P.alpha_fuse);
    this->get_parameter("beta_vision", P.beta_vision);
    auto Hvec = this->get_parameter("H").as_double_array();
    P.Hflat = Hvec; this->get_parameter("meas_dim", P.meas_dim);
    int N = P.seg_N;
    if (P.meas_dim==0){ P.meas_dim = 3*N; } // 默认每段三路传感
    if ((int)P.Hflat.size() != 2*N * P.meas_dim){
      // 若未提供完整矩阵，使用单位阵近似（截取/扩展）
      P.Hflat.assign(2*N * P.meas_dim, 0.0);
      for (int i=0;i<2*N && i<P.meas_dim; ++i) P.Hflat[i*P.meas_dim + i] = 1.0;
    }
    H = Eigen::Map<Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>>(P.Hflat.data(), 2*N, P.meas_dim);
    kappa = Eigen::VectorXd::Zero(2*N);
    // 订阅与发布
    sub_fbg = this->create_subscription<std_msgs::msg::Float64MultiArray>("fbg_strain", 10, std::bind(&Node::on_meas, this, std::placeholders::_1));
    sub_res = this->create_subscription<std_msgs::msg::Float64MultiArray]>("resistive_grid", 10, std::bind(&Node::on_meas, this, std::placeholders::_1));
    sub_vis = this->create_subscription<geometry_msgs::msg::PoseStamped>("vision_tip", 10, std::bind(&Node::on_vis, this, std::placeholders::_1));
    pub_kappa = this->create_publisher<std_msgs::msg::Float64MultiArray>("kappa_est", 10);
    pub_tip   = this->create_publisher<geometry_msgs::msg::PoseStamped>("tip_pose", 10);
    pub_shape = this->create_publisher<geometry_msgs::msg::PoseArray>("shape", 10);
    timer = this->create_wall_timer(std::chrono::duration<double>(P.dt), std::bind(&Node::step, this));
    RCLCPP_INFO(get_logger(), "shape_sensing_closedloop ready. N=%d", N);
  }

private:
  Params P;
  Eigen::MatrixXd H;
  Eigen::VectorXd kappa;
  Eigen::VectorXd s_sum; int s_count{0};
  bool have_vis{false}; geometry_msgs::msg::PoseStamped vis;

  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr sub_fbg;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr sub_res;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr sub_vis;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr pub_kappa;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pub_tip;
  rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr pub_shape;
  rclcpp::TimerBase::SharedPtr timer;

  void on_meas(const std_msgs::msg::Float64MultiArray::SharedPtr msg){
    // 累积一个控制周期的感测数据（FBG 与阻性传感共用此函数）
    if ((int)msg->data.size()!=P.meas_dim){ RCLCPP_WARN(get_logger(),"meas size(%zu)!=M(%d)", msg->data.size(), P.meas_dim); return; }
    Eigen::VectorXd v = Eigen::Map<const Eigen::VectorXd>(msg->data.data(), P.meas_dim);
    if (s_sum.size()!=P.meas_dim) s_sum = Eigen::VectorXd::Zero(P.meas_dim);
    s_sum += v; s_count++;
  }
  void on_vis(const geometry_msgs::msg::PoseStamped::SharedPtr msg){ vis=*msg; have_vis=true; }

  void step(){
    // 1) 传感器融合得到原始曲率估计
    if (s_count>0){
      Eigen::VectorXd s = s_sum / (double)s_count; s_sum.setZero(); s_count=0;
      Eigen::VectorXd k_est = H * s;
      kappa = P.alpha_fuse * k_est + (1.0-P.alpha_fuse) * kappa;
    }
    // 2) 由曲率重建整条曲线与末端位姿
    Eigen::Vector3d p; Eigen::Matrix3d R; std::vector<Eigen::Isometry3d> frames;
    forward(kappa, p, R, frames);
    // 3) 利用视觉误差微调曲率
    if (have_vis){
      Eigen::Vector3d pd(vis.pose.position.x, vis.pose.position.y, vis.pose.position.z);
      Eigen::Matrix3d Rd = Eigen::Quaterniond(vis.pose.orientation.w, vis.pose.orientation.x, vis.pose.orientation.y, vis.pose.orientation.z).normalized().toRotationMatrix();
      Eigen::Matrix<double,6,1> e = util::poseError(p,R,pd,Rd);
      Eigen::MatrixXd J = tip_jacobian(kappa);
      Eigen::VectorXd dk = P.beta_vision * (J.transpose() * (Eigen::Matrix<double,6,6>::Identity()) * e);
      // 简化处理：沿梯度方向校正
      kappa += dk * P.dt;
    }
    // 发布估计结果
    geometry_msgs::msg::PoseStamped tip; tip.header.frame_id="base"; tip.pose=util::toPoseMsg(p,R);
    pub_tip->publish(tip);
    std_msgs::msg::Float64MultiArray kmsg; kmsg.data.resize(kappa.size());
    for (int i=0;i<kappa.size(); ++i) kmsg.data[i]=kappa(i);
    pub_kappa->publish(kmsg);
    geometry_msgs::msg::PoseArray pa; pa.header.frame_id="base";
    for (auto& T: frames) pa.poses.push_back(util::toPoseMsg(T.translation(), T.linear()));
    pub_shape->publish(pa);
  }

  // 与 cosserat_mpc_controller 共用的几何前向及雅可比求解
  void forward(const Eigen::VectorXd& kap, Eigen::Vector3d& p_out, Eigen::Matrix3d& R_out, std::vector<Eigen::Isometry3d>& frames){
    int N = P.seg_N;
    double ds = P.length / N;
    Eigen::Vector3d p = Eigen::Vector3d::Zero();
    Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
    frames.clear();
    for (int i=0;i<N; ++i){
      double ky = kap(i), kz = kap(N+i);
      Eigen::Vector3d omega(0.0, kz, -ky);
      Eigen::Matrix3d dR = util::expm_so3(omega * ds);
      Eigen::Vector3d ex = R.col(0);
      p += ex * ds;
      R = R * dR;
      Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
      T.linear() = R; T.translation() = p;
      frames.push_back(T);
    }
    p_out=p; R_out=R;
  }
  Eigen::MatrixXd tip_jacobian(const Eigen::VectorXd& kap){
    int N = P.seg_N;
    Eigen::MatrixXd J(6, 2*N);
    Eigen::Vector3d p0; Eigen::Matrix3d R0; std::vector<Eigen::Isometry3d> dump;
    forward(kap, p0, R0, dump);
    double eps=1e-5;
    for (int j=0;j<2*N; ++j){
      Eigen::VectorXd k2 = kap; k2(j)+=eps;
      Eigen::Vector3d p1; Eigen::Matrix3d R1;
      forward(k2, p1, R1, dump);
      Eigen::Matrix<double,6,1> de = util::poseError(p0,R0,p1,R1);
      J.col(j)=de/eps;
    }
    return J;
  }
};

} // 命名空间 shape_sensing_closedloop 结束
