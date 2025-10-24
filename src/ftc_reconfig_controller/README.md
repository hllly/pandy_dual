# ftc_reconfig_controller

**容错控制（FTC）**：当执行器/传感器退化时，使用**健康权重**做再分配，优先使用健康关节，同时对接触力做“软化”。

- 订阅：`/joint_states`、`~target_pose`、（可选）FT `~ft_topic`、`~joint_health_in`（`Float64MultiArray`，长度=DOF）  
- 发布：`torque_cmd`（`Float64MultiArray`）、`ftc_mode`（`NOMINAL/DEGRADED`）  
- 参数：`joint_health`（初始）、`Kp/Kd`、`tau_limit`、`soften_on_contact` 等（见 `config/params.yaml`）。

> `joint_health_in` 任意时刻输入 `[w1..wn]`（0=故障，1=正常）即可触发重构。
