# variable_compliance_controller

**可变刚度/阻尼（VSA/VDC）**：根据**位置误差**与**接触力**在线调度任务空间的 `K/D`，远离目标时提高刚度、接触力偏大时降低刚度并增阻尼，兼顾灵敏跟随与安全顺应。

- 控制律：`W = K(e)·e − D(e,F)·ẋ`，`τ = Jᵀ W + G + B_v q̇`
- 订阅：`/joint_states`、`~target_pose`、`/ft_sensor`
- 参数：
  - `Kmin/Kmax/Dmin/Dmax`（6 维 min/max）
  - 调度阈值：`e_low/e_high`（位置误差门槛）、`F_thr`（接触力阈值）
  - `gravity_comp`、`viscous`、`torque_limit`

> 若你有明确的任务阶段（如：靠近→接触→插入），也可将 `K/D` 按阶段切换；把阶段话题或条件告诉我，我可替换为状态机调度。
