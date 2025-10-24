# rta_supervisor

**RTA（运行时保障）/ 监督切换**：当学习策略有风险时，平滑切回安全控制器。

- 订阅：`agent_tau`、`safe_tau`（可选）、`/joint_states`、`wrench`（可选）  
- 发布：`torque_cmd`（混合输出）、`mode`（`SAFE/LEARN`）  
- 原理：用动力学近似在 `horizon_steps` 内预测最小安全裕度 `h_min`，合成风险与外力幅值，双阈值回滞切换并通过 `blend_rate` 平滑。
