# admittance_controller

**受纳控制（Admittance）**：将外部力/力矩（来自 `/ft_sensor`）通过虚拟质量–阻尼–刚度 *(Ma, Da, Ka)* 形成**参考末端位姿/速度**，再用任务空间 PD 生成力指令并通过 `Jᵀ` 映射为关节力矩。

- 订阅：
  - `/joint_states`、`~target_pose`（可选，作为“期望位姿”）、`/ft_sensor`（`geometry_msgs/WrenchStamped`）
- 发布：`/<pkg>/torque_cmd`
- 参数（`params.yaml`）：
  - `Ma/Da/Ka`（6 维，默认 `[5,5,5, 0.5,0.5,0.5]`、`[120,...]`、`[400,...]`）
  - 任务空间 PD：`Kp/Kd`（默认 `[200,...]`、`[30,...]`）
  - `gravity_comp`（默认 `true`）、`viscous`、`torque_limit`
- 提示：实际工程中需把传感器到工具坐标的变换补上（本实现假设一致）。
