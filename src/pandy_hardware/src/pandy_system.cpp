// 作者: hll（联系: 1757853547@qq.com）
#include "pandy_hardware/pandy_system.hpp"
#include <pluginlib/class_list_macros.hpp>
#include <chrono>
#include <cmath>

using namespace std::chrono_literals;
namespace dh = pandy_hardware;
using dh::DataType;

namespace pandy_hardware {

static constexpr uint8_t CMD_PARAM_READ  = 0x1E;
static constexpr uint8_t CMD_PARAM_WRITE = 0x1F;
/* configurable via params */
/* configurable via params */
/* configurable via params */

static constexpr uint16_t ADDR_ANGLE = 38001;
static constexpr uint16_t ADDR_SPEED = 38002;
static constexpr uint16_t ADDR_TORQUE= 38003;

hardware_interface::CallbackReturn DaranSystem::on_init(const hardware_interface::HardwareInfo& info){
  if (hardware_interface::SystemInterface::on_init(info) != hardware_interface::CallbackReturn::SUCCESS) {
    return hardware_interface::CallbackReturn::ERROR;
  }
  can_if_ = info.hardware_parameters.count("can_interface") ? info.hardware_parameters.at("can_interface") : "vcan0";
  joints_.clear();
  for (const auto& j : info.joints) {
    JointCfg cfg;
    cfg.name = j.name;
    auto it = j.parameters.find("node_id");
    cfg.node_id = it==j.parameters.end() ? 0 : static_cast<uint8_t>(std::stoi(it->second));
    auto it2 = j.parameters.find("speed_limit_rpm");
    if (it2!=j.parameters.end()) cfg.speed_limit_rpm = std::stof(it2->second);
    auto it3 = j.parameters.find("torque_limit_nm");
    if (it3!=j.parameters.end()) cfg.torque_limit_nm = std::stof(it3->second);
    auto it4 = j.parameters.find("direction");
    if (it4!=j.parameters.end()) cfg.direction = std::stof(it4->second);
    auto it5 = j.parameters.find("zero_offset_deg");
    if (it5!=j.parameters.end()) cfg.zero_offset_deg = std::stof(it5->second);
    joints_.push_back(cfg);
  }
  size_t n = joints_.size();
  cmd_pos_.assign(n, 0.0);
  st_pos_.assign(n, 0.0);
  st_vel_.assign(n, 0.0);
  st_eff_.assign(n, 0.0);
  node_ = rclcpp::Node::make_shared("pandy_system");
  srv_order_ = node_->create_service<pandy_interfaces::srv::SystemOrder>("~/system_order",
    [this](const std::shared_ptr<pandy_interfaces::srv::SystemOrder::Request> req,
           std::shared_ptr<pandy_interfaces::srv::SystemOrder::Response> res){
      res->ok = send_system_order(req->node_id, req->order_num, req->order_flag);
    });
  srv_pread_ = node_->create_service<pandy_interfaces::srv::ParamRead>("~/param_read",
    [this](const std::shared_ptr<pandy_interfaces::srv::ParamRead::Request> req,
           std::shared_ptr<pandy_interfaces::srv::ParamRead::Response> res){
      std::array<uint8_t,8> r{};
      bool ok = param_read(req->node_id, req->address, req->data_type, r);
      res->ok = ok;
      if(!ok) return;
      switch(req->data_type){
        case DataType::DT_FLOAT: res->f32 = get_f32(r.data()+4); break;
        case DataType::DT_U16: res->u16 = get_u16(r.data()+4); break;
        case DataType::DT_S16: res->s16 = (int16_t)get_u16(r.data()+4); break;
        case DataType::DT_U32: res->u32 = get_u32(r.data()+4); break;
        case DataType::DT_S32: res->s32 = (int32_t)get_u32(r.data()+4); break;
      }
    });
  srv_pwrite_ = node_->create_service<pandy_interfaces::srv::ParamWrite>("~/param_write",
    [this](const std::shared_ptr<pandy_interfaces::srv::ParamWrite::Request> req,
           std::shared_ptr<pandy_interfaces::srv::ParamWrite::Response> res){
      std::array<uint8_t,8> payload{};
      put_u16(payload.data()+0, req->address);
      put_u16(payload.data()+2, req->data_type);
      switch(req->data_type){
        case DataType::DT_FLOAT: put_f32(payload.data()+4, req->f32); break;
        case DataType::DT_U16: put_u16(payload.data()+4, req->u16); break;
        case DataType::DT_S16: put_u16(payload.data()+4, (uint16_t)req->s16); break;
        case DataType::DT_U32: put_u32(payload.data()+4, req->u32); break;
        case DataType::DT_S32: put_u32(payload.data()+4, (uint32_t)req->s32); break;
      }
      res->ok = param_write(req->node_id, req->address, req->data_type, payload);
    });
  // 附加服务接口
  srv_raw_ = node_->create_service<pandy_interfaces::srv::RawCommand>("~/raw_command",
    [this](const std::shared_ptr<pandy_interfaces::srv::RawCommand::Request> req,
           std::shared_ptr<pandy_interfaces::srv::RawCommand::Response> res){
      res->ok = send_raw(req->node_id, req->cmd_id, req->payload.data());
    });
  srv_vel_ = node_->create_service<pandy_interfaces::srv::SetVelocity>("~/set_velocity",
    [this](const std::shared_ptr<pandy_interfaces::srv::SetVelocity::Request> req,
           std::shared_ptr<pandy_interfaces::srv::SetVelocity::Response> res){
      res->ok = send_velocity(req->node_id, req->velocity_rads);
    });
  srv_tor_ = node_->create_service<pandy_interfaces::srv::SetTorque>("~/set_torque",
    [this](const std::shared_ptr<pandy_interfaces::srv::SetTorque::Request> req,
           std::shared_ptr<pandy_interfaces::srv::SetTorque::Response> res){
      res->ok = send_torque(req->node_id, req->torque_nm);
    });
  return hardware_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> DaranSystem::export_state_interfaces(){
  std::vector<hardware_interface::StateInterface> si;
  for (size_t i=0;i<joints_.size();++i){
    si.emplace_back(joints_[i].name, hardware_interface::HW_IF_POSITION, &st_pos_[i]);
    si.emplace_back(joints_[i].name, hardware_interface::HW_IF_VELOCITY, &st_vel_[i]);
    si.emplace_back(joints_[i].name, hardware_interface::HW_IF_EFFORT,   &st_eff_[i]);
  }
  return si;
}

std::vector<hardware_interface::CommandInterface> DaranSystem::export_command_interfaces(){
  std::vector<hardware_interface::CommandInterface> ci;
  for (size_t i=0;i<joints_.size();++i){
    ci.emplace_back(joints_[i].name, hardware_interface::HW_IF_POSITION, &cmd_pos_[i]);
  }
  return ci;
}

hardware_interface::CallbackReturn DaranSystem::on_configure(const rclcpp_lifecycle::State &){
  try{
    can_ = std::make_unique<CanSocket>(can_if_);
  } catch(const std::exception& e){
    RCLCPP_ERROR(node_->get_logger(), "CAN open failed: %s", e.what());
    return hardware_interface::CallbackReturn::ERROR;
  }
    // 读取可选的命令 ID
  node_->declare_parameter<int>("cmd_id/system", CMD_ID_SYSTEM_);
  node_->declare_parameter<int>("cmd_id/set_angle_adapt", CMD_ID_SET_ANGLE_ADAPT_);
  node_->declare_parameter<int>("cmd_id/get_state", CMD_ID_GET_STATE_);
  node_->declare_parameter<int>("cmd_id/set_velocity", CMD_ID_SET_VEL_);
  node_->declare_parameter<int>("cmd_id/set_torque", CMD_ID_SET_TOR_);
  CMD_ID_SYSTEM_ = (uint8_t)node_->get_parameter("cmd_id/system").as_parameter_value().get<int>();
  CMD_ID_SET_ANGLE_ADAPT_ = (uint8_t)node_->get_parameter("cmd_id/set_angle_adapt").as_parameter_value().get<int>();
  CMD_ID_GET_STATE_ = (uint8_t)node_->get_parameter("cmd_id/get_state").as_parameter_value().get<int>();
  CMD_ID_SET_VEL_ = (uint8_t)node_->get_parameter("cmd_id/set_velocity").as_parameter_value().get<int>();
  CMD_ID_SET_TOR_ = (uint8_t)node_->get_parameter("cmd_id/set_torque").as_parameter_value().get<int>();
  RCLCPP_INFO(node_->get_logger(), "Configured on %s with %zu joints (cmds: sys=0x%02X, pos=0x%02X, get=0x%02X, vel=0x%02X, tor=0x%02X)", can_if_.c_str(), joints_.size(), CMD_ID_SYSTEM_, CMD_ID_SET_ANGLE_ADAPT_, CMD_ID_GET_STATE_, CMD_ID_SET_VEL_, CMD_ID_SET_TOR_);
  // 附加服务接口
  srv_raw_ = node_->create_service<pandy_interfaces::srv::RawCommand>("~/raw_command",
    [this](const std::shared_ptr<pandy_interfaces::srv::RawCommand::Request> req,
           std::shared_ptr<pandy_interfaces::srv::RawCommand::Response> res){
      res->ok = send_raw(req->node_id, req->cmd_id, req->payload.data());
    });
  srv_vel_ = node_->create_service<pandy_interfaces::srv::SetVelocity>("~/set_velocity",
    [this](const std::shared_ptr<pandy_interfaces::srv::SetVelocity::Request> req,
           std::shared_ptr<pandy_interfaces::srv::SetVelocity::Response> res){
      res->ok = send_velocity(req->node_id, req->velocity_rads);
    });
  srv_tor_ = node_->create_service<pandy_interfaces::srv::SetTorque>("~/set_torque",
    [this](const std::shared_ptr<pandy_interfaces::srv::SetTorque::Request> req,
           std::shared_ptr<pandy_interfaces::srv::SetTorque::Response> res){
      res->ok = send_torque(req->node_id, req->torque_nm);
    });
  return hardware_interface::CallbackReturn::SUCCESS;
}
hardware_interface::CallbackReturn DaranSystem::on_activate(const rclcpp_lifecycle::State &){ return hardware_interface::CallbackReturn::SUCCESS; }
hardware_interface::CallbackReturn DaranSystem::on_deactivate(const rclcpp_lifecycle::State &){ return hardware_interface::CallbackReturn::SUCCESS; }

hardware_interface::return_type DaranSystem::read(const rclcpp::Time&, const rclcpp::Duration&){
  for (size_t i=0;i<joints_.size();++i){
    float ang_deg=0.f, spd_rpm=0.f, tq_nm=0.f;
    if (read_three_state(joints_[i].node_id, ang_deg, spd_rpm, tq_nm)){
      // 按零位与方向转换，ROS 侧期望单位为弧度
      float mech = ang_deg;
      float rad = ( (mech - joints_[i].zero_offset_deg) * M_PI / 180.0f ) * joints_[i].direction;
      st_pos_[i] = rad;
      st_vel_[i] = (spd_rpm * 2.0 * M_PI) / 60.0 * joints_[i].direction;
      st_eff_[i] = tq_nm;
    }
  }
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type DaranSystem::write(const rclcpp::Time&, const rclcpp::Duration&){
  for (size_t i=0;i<joints_.size();++i){
    // ROS 侧使用弧度制且正向为默认方向，这里转换为机械侧的角度（单位度）
    float desired_rad = static_cast<float>(cmd_pos_[i]);
    float mech_deg = ( desired_rad / joints_[i].direction ) * 180.0f / M_PI + joints_[i].zero_offset_deg;
    uint16_t speed_01 = (uint16_t)std::max(0.0f, std::min(65535.0f, joints_[i].speed_limit_rpm * 100.0f));
    uint16_t torque_01= (uint16_t)std::max(0.0f, std::min(65535.0f, joints_[i].torque_limit_nm * 100.0f));
    set_angle_adaptive(joints_[i].node_id, mech_deg, speed_01, torque_01);
  }
  return hardware_interface::return_type::OK;
}

bool DaranSystem::send_system_order(uint8_t node_id, uint32_t order_num, uint16_t order_flag){
  uint8_t payload[8]{};
  put_u32(payload+0, order_num);
  put_u16(payload+4, order_flag);
  can_frame f = make_frame(node_id, CMD_ID_SYSTEM_, payload);
  return can_->send(f);
}

bool DaranSystem::param_read(uint8_t node_id, uint16_t address, uint16_t dtype, std::array<uint8_t,8>& resp){
  uint8_t payload[8]{};
  put_u16(payload+0, address);
  put_u16(payload+2, dtype);
  can_frame f = make_frame(node_id, CMD_PARAM_READ, payload);
  if (!can_->send(f)) return false;
  can_frame r{};
  if (!can_->recv(r)) return false;
  if (r.can_id != f.can_id) return false;
  std::memcpy(resp.data(), r.data, 8);
  return true;
}

bool DaranSystem::param_write(uint8_t node_id, uint16_t, uint16_t, const std::array<uint8_t,8>& payload){
  can_frame f = make_frame(node_id, CMD_PARAM_WRITE, payload.data());
  return can_->send(f);
}

bool DaranSystem::read_three_state(uint8_t node_id, float& angle_deg, float& speed_rpm, float& torque_nm){
  uint8_t payload[8]{};
  can_frame f = make_frame(node_id, CMD_ID_GET_STATE_, payload);
  if (!can_->send(f)) return false;
  can_frame r{};
  if (!can_->recv(r)) return false;
  if (r.can_id != f.can_id) return false;
  float a = get_f32(r.data+0);
  uint16_t s01 = get_u16(r.data+4);
  uint16_t t01 = get_u16(r.data+6);
  if (std::isfinite(a)) {
    angle_deg = a;
    speed_rpm = s01 * 0.01f;
    torque_nm = t01 * 0.01f;
    return true;
  }
  return false;
}

bool DaranSystem::set_angle_adaptive(uint8_t node_id, float angle_deg, uint16_t speed_rpm_01, uint16_t torque_nm_01){
  uint8_t payload[8]{};
  put_f32(payload+0, angle_deg);
  put_u16(payload+4, speed_rpm_01);
  put_u16(payload+6, torque_nm_01);
  can_frame f = make_frame(node_id, CMD_ID_SET_ANGLE_ADAPT_, payload);
  return can_->send(f);
}

bool DaranSystem::send_raw(uint8_t node_id, uint8_t cmd_id, const uint8_t payload[8]){
  can_frame f = make_frame(node_id, cmd_id, payload);
  return can_->send(f);
}

bool DaranSystem::send_velocity(uint8_t node_id, float vel_rads){
  // 将 rad/s 映射为 rpm*100 的 u16 编码
  float rpm = vel_rads * 60.0f / (2.0f * M_PI);
  uint16_t s01 = (uint16_t)std::max(0.0f, std::min(65535.0f, std::fabs(rpm) * 100.0f));
  uint8_t p[8]{}; put_u16(p+0, s01);
  // order_flag 的符号位协议尚未明确，原演示通过第 2 字节标记方向（0=正向，1=反向）
  p[2] = (rpm>=0.0f)?0:1;
  can_frame f = make_frame(node_id, CMD_ID_SET_VEL_, p);
  return can_->send(f);
}

bool DaranSystem::send_torque(uint8_t node_id, float tq_nm){
  uint16_t t01 = (uint16_t)std::max(0.0f, std::min(65535.0f, std::fabs(tq_nm) * 100.0f));
  uint8_t p[8]{}; put_u16(p+0, t01); p[2] = (tq_nm>=0.0f)?0:1;
  can_frame f = make_frame(node_id, CMD_ID_SET_TOR_, p);
  return can_->send(f);
}

} // 匿名命名空间结束

PLUGINLIB_EXPORT_CLASS(pandy_hardware::DaranSystem, hardware_interface::SystemInterface)
