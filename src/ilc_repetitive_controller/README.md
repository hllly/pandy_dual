# ilc_repetitive_controller

**迭代学习控制（ILC）**（重复任务）  
- 基线 PD 生成 `v=q̈_ref` 并通过 `τ = M v + C + G + B_v q̇` 输出；
- 在**每次重复周期**（`T_cycle`，离散 `N_samples`）中，记录误差 `e_k[i]`；周期结束后更新**前馈力矩序列**  
  `ff_{k+1}[i] = ff_k[i] + α e_k[i]`（逐点学习，学习率 `learning_gain`）。  
- 下一周期在相同时间索引叠加 `ff`，使误差逐次收敛。可选将 `ff` 存 CSV。

**参数**：
- `cycle_time`、`N_samples`、`learning_gain`、`save_csv/csv_path`；
- `kp/kd`、`viscous/torque_limit`。

**使用流程**：
1. `ros2 service call /ilc_repetitive_controller/start_cycle std_srvs/srv/Trigger {{}}`  
2. 正常发布 `~joint_target` 轨迹（每周期相同）；  
3. 周期自动结束或 `stop_cycle` 触发后，学习一次并进入下一轮。
