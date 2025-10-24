# phri_impedance_controller

**pHRI 合规控制**：低阻抗的笛卡尔阻抗 + 末端力矩限幅；可选接入外力/力矩传感，靠近极限时自动“软化”。

- 订阅：`/joint_states`、`~target_pose`（`PoseStamped`）、（可选）`~wrench_topic`（`WrenchStamped`）  
- 发布：`torque_cmd`（`Float64MultiArray`）、`ee_pose`  
- 服务：`~hold_current`、`~estop`  

参数见 `config/params.yaml`：`Kp/Kd`、`force_limit`、`torque_limit`、`posture_kp/kd`、`dt`、`base/tip`。
