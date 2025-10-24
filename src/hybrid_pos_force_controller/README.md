# hybrid_pos_force_controller

**混合位置–力控制**：用选择矩阵 `S_p` 在 6 个轴上划分“位置通道”和“力通道”。  
- 位置通道：`W_p = Kp·e - Kd·ẋ`  
- 力通道：`W_f = Kf·(F_d − F_m) − Df·ẋ`  
- 合成：`W = S_p W_p + (I−S_p) W_f`，并经 `τ = Jᵀ W` 映射为关节力矩（附加 `G(q)` 及黏性摩擦）。

- 订阅：`/joint_states`、`~target_pose`、`~target_wrench`、`/ft_sensor`
- 发布：`/<pkg>/torque_cmd`
- 参数：
  - `Sp`（长度 6 的 0/1 数组；默认 XYZ 位置、RPY 力）
  - `Kp/Kd`（位置通道）与 `Kf/Df`（力通道）
  - `gravity_comp`、`viscous`、`torque_limit`
- 注意：若传感器坐标 ≠ 工具坐标，请在上游做坐标变换。
