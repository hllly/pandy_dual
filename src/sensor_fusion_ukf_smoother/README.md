# sensor_fusion_ukf_smoother

**UKF 传感器融合 + 固定滞后平滑**  
- 状态：`x=[q; q̇]`（长度 `2*DOF`），过程：`q' = q + q̇ dt`，`q̇' = q̇ + w`。  
- 观测：
  - `joint_states`（直接量测 `q`/`q̇`，可选各自噪声）
  - `~vision_pose`（`geometry_msgs/PoseStamped`，用 KDL 前向解算构造观测 `h(q)=[p; rvec]`）
- 平滑：可选**固定滞后**（窗口 `lag_steps`）的 RTS 近似平滑。

发布：`~state`（滤波）、`~state_smoothed`（平滑后）。
