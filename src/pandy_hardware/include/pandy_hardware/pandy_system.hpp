// 作者: hll（联系: 1757853547@qq.com）
#pragma once
#include <rclcpp/rclcpp.hpp>
#include <hardware_interface/system_interface.hpp>
#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <vector>
#include <string>
#include <optional>
#include "pandy_hardware/can_lowlevel.hpp"
#include "pandy_interfaces/srv/param_read.hpp"
#include "pandy_interfaces/srv/param_write.hpp"
#include "pandy_interfaces/srv/raw_command.hpp"
#include "pandy_interfaces/srv/set_velocity.hpp"
#include "pandy_interfaces/srv/set_torque.hpp"
#include "pandy_interfaces/srv/system_order.hpp"

namespace pandy_hardware {

struct JointCfg {
  std::string name;
  uint8_t node_id;
  float speed_limit_rpm{600.0f};
  float torque_limit_nm{10.0f};
  float direction{1.0f};      // 方向标志（+1 或 -1）
  float zero_offset_deg{0.0f}; // 机械零位偏移（单位度）
};

class DaranSystem : public hardware_interface::SystemInterface {
public:
  RCLCPP_SHARED_PTR_DEFINITIONS(DaranSystem)
  DaranSystem() = default;

  hardware_interface::CallbackReturn on_init(const hardware_interface::HardwareInfo& info) override;
  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;
  hardware_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::return_type read(const rclcpp::Time& time, const rclcpp::Duration& period) override;
  hardware_interface::return_type write(const rclcpp::Time& time, const rclcpp::Duration& period) override;

private:
  // 可配置的命令 ID（默认值为常用设定）
  uint8_t CMD_ID_SYSTEM_ = 0x08;
  uint8_t CMD_ID_SET_ANGLE_ADAPT_ = 0x0B;
  uint8_t CMD_ID_GET_STATE_ = 0x24;
  uint8_t CMD_ID_SET_VEL_ = 0x13;
  uint8_t CMD_ID_SET_TOR_ = 0x14;

  rclcpp::Node::SharedPtr node_;
  std::unique_ptr<CanSocket> can_;
  std::string can_if_{"vcan0"};
  std::vector<JointCfg> joints_;

  std::vector<double> cmd_pos_;
  std::vector<double> st_pos_, st_vel_, st_eff_;

  rclcpp::Service<pandy_interfaces::srv::SystemOrder>::SharedPtr srv_order_;
  rclcpp::Service<pandy_interfaces::srv::ParamRead>::SharedPtr srv_pread_;
  rclcpp::Service<pandy_interfaces::srv::ParamWrite>::SharedPtr srv_pwrite_;
  rclcpp::Service<pandy_interfaces::srv::RawCommand>::SharedPtr srv_raw_;
  rclcpp::Service<pandy_interfaces::srv::SetVelocity>::SharedPtr srv_vel_;
  rclcpp::Service<pandy_interfaces::srv::SetTorque>::SharedPtr srv_tor_;

  bool send_system_order(uint8_t node_id, uint32_t order_num, uint16_t order_flag);
  bool param_read(uint8_t node_id, uint16_t address, uint16_t dtype, std::array<uint8_t,8>& resp);
  bool param_write(uint8_t node_id, uint16_t address, uint16_t dtype, const std::array<uint8_t,8>& payload);
  bool read_three_state(uint8_t node_id, float& angle_deg, float& speed_rpm, float& torque_nm);
  bool set_angle_adaptive(uint8_t node_id, float angle_deg, uint16_t speed_rpm_01, uint16_t torque_nm_01);
  bool send_raw(uint8_t node_id, uint8_t cmd_id, const uint8_t payload[8]);
  bool send_velocity(uint8_t node_id, float vel_rads);
  bool send_torque(uint8_t node_id, float tq_nm);
};

} // 命名空间终止
