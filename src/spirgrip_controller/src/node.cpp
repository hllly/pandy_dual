#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/path.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <Eigen/Dense>
// 作者: pj（联系: 1757853547@qq.com）
// 功能: Spirgrip 控制节点入口
#include "core.hpp"

using std::placeholders::_1;

namespace spir {

class Node : public rclcpp::Node {
public:
  Node() : rclcpp::Node("spirgrip_controller"){
    // 参数默认值设置
    p_.num_tendons = this->declare_parameter<int>("num_tendons", 3);
    p_.radius = this->declare_parameter<double>("radius", 0.01);
    p_.length = this->declare_parameter<double>("length", 0.15);
    p_.Bx = this->declare_parameter<double>("Bx", 0.5);
    p_.By = this->declare_parameter<double>("By", 0.5);
    p_.Bz = this->declare_parameter<double>("Bz", 0.02);
    p_.T_min = this->declare_parameter<double>("T_min", 1.0);
    p_.T_max = this->declare_parameter<double>("T_max", 30.0);
    p_.mpc_horizon = this->declare_parameter<int>("mpc_horizon", 5);
    p_.dt = this->declare_parameter<double>("dt", 0.02);
    p_.w_tip_pos = this->declare_parameter<double>("w_tip_pos", 10.0);
    p_.w_tip_rot = this->declare_parameter<double>("w_tip_rot", 3.0);
    p_.w_kappa   = this->declare_parameter<double>("w_kappa", 0.1);
    p_.w_tension = this->declare_parameter<double>("w_tension", 1e-3);
    p_.mpc_iters = this->declare_parameter<int>("mpc_iters", 5);
    p_.obs_gain  = this->declare_parameter<double>("obs_gain", 0.4);
    auto angs = this->declare_parameter<std::vector<double>>("tendon_angles_deg", std::vector<double>{});
    tendon_angles_rad_.clear();
    if (angs.empty()){
      for (int i=0;i<p_.num_tendons; ++i) tendon_angles_rad_.push_back(2.0*M_PI*i/p_.num_tendons);
    } else {
      for (auto d : angs) tendon_angles_rad_.push_back(d * M_PI/180.0);
    }

    // 输入输出接口
    sub_des_pose_ = this->create_subscription<geometry_msgs::msg::PoseStamped>("~desired_tip", 10, std::bind(&Node::on_desired, this, _1));
    sub_meas_pose_= this->create_subscription<geometry_msgs::msg::PoseStamped>("~measured_tip", 10, std::bind(&Node::on_measured, this, _1));
    pub_tension_  = this->create_publisher<std_msgs::msg::Float64MultiArray>("~tension_cmd", 10);
    pub_path_     = this->create_publisher<nav_msgs::msg::Path>("~shape", 10);
    pub_marker_   = this->create_publisher<visualization_msgs::msg::Marker>("~shape_marker", 10);
    srv_relax_    = this->create_service<std_srvs::srv::Trigger>("~relax",
      [this](auto, auto res){ relax(); res->success=true; res->message="relaxed"; });

    // 初始化模块
    mpc_.configure(p_, tendon_angles_rad_);
    st_.tension = Eigen::VectorXd::Constant(p_.num_tendons, p_.T_min);
    st_.kappa.setZero();
    spir::fk_constant_strain(st_.kappa, p_.length, st_.R, st_.p);

    timer_ = this->create_wall_timer(std::chrono::duration<double>(p_.dt), std::bind(&Node::loop, this));
    RCLCPP_INFO(get_logger(), "SpiRobs controller ready. tendons=%d length=%.3f m radius=%.3f m", p_.num_tendons, p_.length, p_.radius);
  }

private:
  Params p_;
  State st_;
  MPC mpc_;
  std::vector<double> tendon_angles_rad_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr sub_des_pose_, sub_meas_pose_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr pub_tension_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pub_path_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr pub_marker_;
  rclcpp::TimerBase::SharedPtr timer_;

  // 期望末端位姿（位置与旋转向量）
  Eigen::Vector3d p_des_{0.0, 0.0, 0.10}; // 默认保持向前 10 cm
  Eigen::Vector3d rv_des_{0.0, 0.0, 0.0};
  bool have_des_{false};
  // 末端测量（可选）
  std::optional<Eigen::Vector3d> p_meas_;
  std::optional<Eigen::Vector3d> rv_meas_;

  void relax(){
    st_.kappa.setZero();
    st_.tension.setConstant(p_.T_min);
    spir::fk_constant_strain(st_.kappa, p_.length, st_.R, st_.p);
  }

  void on_desired(const geometry_msgs::msg::PoseStamped::SharedPtr msg){
    p_des_ = Eigen::Vector3d(msg->pose.position.x, msg->pose.position.y, msg->pose.position.z);
    // 四元数转换为旋转向量
    Eigen::Quaterniond q(msg->pose.orientation.w, msg->pose.orientation.x, msg->pose.orientation.y, msg->pose.orientation.z);
    Eigen::AngleAxisd aa(q);
    rv_des_ = aa.axis() * aa.angle();
    have_des_ = true;
  }

  void on_measured(const geometry_msgs::msg::PoseStamped::SharedPtr msg){
    p_meas_ = Eigen::Vector3d(msg->pose.position.x, msg->pose.position.y, msg->pose.position.z);
    Eigen::Quaterniond q(msg->pose.orientation.w, msg->pose.orientation.x, msg->pose.orientation.y, msg->pose.orientation.z);
    Eigen::AngleAxisd aa(q);
    rv_meas_ = aa.axis() * aa.angle();
  }

  void loop(){
    // 若存在测量值则执行观测器更新
    if (p_meas_.has_value() || rv_meas_.has_value()){
      observer_update(st_, p_, p_meas_.has_value()? &(*p_meas_) : nullptr, rv_meas_.has_value()? &(*rv_meas_) : nullptr);
    } else {
      // 否则根据当前 kappa 推进末端位姿
      spir::fk_constant_strain(st_.kappa, p_.length, st_.R, st_.p);
    }

    // 使用 MPC 计算下一步 kappa 以跟踪期望末端位姿
    Eigen::Vector3d kappa_cmd = st_.kappa;
    if (have_des_){
      mpc_.kappa = st_.kappa;
      kappa_cmd = mpc_.step(p_des_, rv_des_);
    }

    // 映射为弯矩并分配腱张力
    Eigen::Vector3d M; M << p_.Bx*kappa_cmd.x(), p_.By*kappa_cmd.y(), p_.Bz*kappa_cmd.z();
    Eigen::VectorXd T = allocate_tension(mpc_.A, M, p_.T_min, p_.T_max, 1e-6, &st_.tension);
    st_.tension = T;
    st_.kappa = kappa_cmd;
    // 重新计算末端位姿
    spir::fk_constant_strain(st_.kappa, p_.length, st_.R, st_.p);

    // 发布张力指令
    std_msgs::msg::Float64MultiArray out; out.data.resize(T.size());
    for (int i=0;i<T.size(); ++i) out.data[i] = T(i);
    pub_tension_->publish(out);

    // 发布形状路径
    publish_shape();
  }

  void publish_shape(){
    nav_msgs::msg::Path path;
    path.header.stamp = now();
    path.header.frame_id = "base_link";
    std::vector<Eigen::Vector3d> pts;
    sample_shape(st_.kappa, p_.length, 25, pts);
    for (auto& P : pts){
      geometry_msgs::msg::PoseStamped ps;
      ps.header = path.header;
      ps.pose.position.x = P.x();
      ps.pose.position.y = P.y();
      ps.pose.position.z = P.z();
      ps.pose.orientation.w = 1.0;
      path.poses.push_back(ps);
    }
    pub_path_->publish(path);

    visualization_msgs::msg::Marker m;
    m.header = path.header;
    m.ns = "spir_shape"; m.id = 0;
    m.type = visualization_msgs::msg::Marker::LINE_STRIP;
    m.action = visualization_msgs::msg::Marker::ADD;
    m.scale.x = 0.002;
    m.color.a = 1.0; m.color.r = 0.1; m.color.g = 0.8; m.color.b = 0.2;
    for (auto& P : pts){
      geometry_msgs::msg::Point gp; gp.x=P.x(); gp.y=P.y(); gp.z=P.z(); m.points.push_back(gp);
    }
    pub_marker_->publish(m);
  }
};

} // 命名空间 spir 结束

int main(int argc, char** argv){
  rclcpp::init(argc, argv);
  auto node = std::make_shared<spir::Node>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
