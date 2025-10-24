#include <controller_interface/controller_interface.hpp>
#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/rclcpp.hpp>
#include <Eigen/Dense>

#include "se3_math.hpp"
// 作者: hll（联系: 1757853547@qq.com）
// 功能: SE(3) 智能阻抗控制器实现
#include "intelligent_impedance.hpp"
#include "robot_kin/robot_kin.hpp"

// === ROS2 控制器插件：将智能阻抗对接 ros2_control ===
class Se3IntImpedanceController : public controller_interface::ControllerInterface {
public:
  Se3IntImpedanceController() = default;

  controller_interface::InterfaceConfiguration command_interface_configuration() const override {
    controller_interface::InterfaceConfiguration cfg;
    cfg.type = controller_interface::interface_configuration_type::INDIVIDUAL;
    // TODO: 将下列关节名替换为你硬件导出的接口名
    cfg.names = {
      "joint1/effort","joint2/effort","joint3/effort",
      "joint4/effort","joint5/effort","joint6/effort"
    };
    return cfg;
  }
  controller_interface::InterfaceConfiguration state_interface_configuration() const override {
    controller_interface::InterfaceConfiguration cfg;
    cfg.type = controller_interface::interface_configuration_type::INDIVIDUAL;
    cfg.names = {
      "joint1/position","joint2/position","joint3/position",
      "joint4/position","joint5/position","joint6/position",
      "joint1/velocity","joint2/velocity","joint3/velocity",
      "joint4/velocity","joint5/velocity","joint6/velocity"
    };
    return cfg;
  }

  controller_interface::CallbackReturn on_init() override {
    node_ = get_node();
    params_.dt = node_->declare_parameter<double>("dt", 0.002);
    imp_.setParams(params_);
    RCLCPP_INFO(node_->get_logger(), "Se3IntImpedanceController init, dt=%.6f", params_.dt);
    return controller_interface::CallbackReturn::SUCCESS;
  }

  controller_interface::return_type update(const rclcpp::Time&, const rclcpp::Duration&) override {
    // 1) 读取关节状态
    Eigen::Matrix<double,6,1> q, dq;
    for (int i=0;i<6;i++) {
      q(i) = state_interfaces_[i].get_value();
      dq(i) = state_interfaces_[i+6].get_value();
    }

    // 2) 前向运动学 + 雅可比（与 twist 同坐标系）
    Eigen::Matrix3d R; Eigen::Vector3d p;
    kin_.forwardKinematics(q, R, p);
    Eigen::Matrix<double,6,6> J = kin_.spatialJacobian(q);

    // 3) 末端 twist
    Eigen::Matrix<double,6,1> xi = J * dq;

    // 4) 外力（若有 F/T 传感器，这里读入；示例置零）
    Eigen::Matrix<double,6,1> w_meas = Eigen::Matrix<double,6,1>::Zero();

    // 5) 设定初始目标（第一次循环将当前位置设为目标）
    static bool first_run = true;
    if (first_run) {
      imp_.setDesiredPose(R, p);
      imp_.setDesiredTwist(Eigen::Matrix<double,6,1>::Zero());
      imp_.setDesiredWrench(Eigen::Matrix<double,6,1>::Zero());
      first_run = false;
    }

    // 6) 控制步进
    Eigen::VectorXd tau; Eigen::Matrix<double,6,1> w_cmd;
    imp_.step(R, p, xi, J, w_meas, tau, w_cmd);

    // 7) 写 effort
    for (int i=0;i<6;i++) {
      command_interfaces_[i].set_value(tau(i));
    }
    return controller_interface::return_type::OK;
  }

private:
  rclcpp::Node::SharedPtr node_;
  Se3IntelligentImpedance::Params params_;
  Se3IntelligentImpedance imp_{params_};
  RobotKinematics kin_;
};

PLUGINLIB_EXPORT_CLASS(Se3IntImpedanceController, controller_interface::ControllerInterface)
