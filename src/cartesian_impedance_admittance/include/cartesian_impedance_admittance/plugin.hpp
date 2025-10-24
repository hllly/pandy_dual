// 作者: hll（联系: 1757853547@qq.com）
// 功能: ROS2 控制器插件封装笛卡尔阻抗/Admittance 核心
#pragma once
#include <controller_interface/controller_interface.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/wrench_stamped.hpp>
#include <std_srvs/srv/trigger.hpp>
#include "cartesian_impedance_admittance/core.hpp"

namespace cia {

class CartesianImpController : public controller_interface::ControllerInterface {
public:
  controller_interface::CallbackReturn on_init() override;
  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;
  controller_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::return_type update(const rclcpp::Time& time, const rclcpp::Duration& period) override;

private:
  // 硬件接口句柄
  std::vector<hardware_interface::LoanedCommandInterface> eff_if_;
  std::vector<hardware_interface::LoanedStateInterface> pos_if_, vel_if_;

  // 控制核心及基础参数
  cia::Core core_;
  double dt_{0.002};
  std::string base_link_{"base_link"}, tip_link_{"tool0"};
  double tau_limit_{200.0};

  // 订阅与服务
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr sub_pose_; // 预留接口，当前未使用
  rclcpp::Subscription<geometry_msgs::msg::WrenchStamped>::SharedPtr sub_wrench_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_estop_, srv_hold_;

  // 控制参数（on_configure 时加载）
  cia::ImpedanceParams imp_;
  cia::AdmittanceParams adm_;
  cia::NullspaceParams ns_;
  cia::Limits6 lims_;

  void on_wrench(const geometry_msgs::msg::WrenchStamped::SharedPtr msg);
};

} // 命名空间 cia 结束
