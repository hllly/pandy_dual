# lpv_gain_scheduled_controller

**增益调度 / LPV**：按调度变量 `ρ`（速度范数/工作空间半径/外部话题）在多组 `Kp/Kd` 间**分段线性插值**，实现大范围工况的稳定与性能兼顾。

- 订阅：`/joint_states`、`~target_pose`、（可选）`~rho_topic`（当 `rho_mode=topic`）  
- 发布：`torque_cmd`（`Float64MultiArray`）、`rho_debug`（当前 `ρ` 值）  
- 参数：`rho_breakpoints` + `Kp_table/Kd_table`（每行 6 个，按 `x y z rx ry rz`），`tau_limit`。

> 需要真·LPV（如 LQR `K(ρ)` 网格）也可把 `Ku_table` 的数据网格化接入——这个版本先提供 PD 插值，方便上手。
