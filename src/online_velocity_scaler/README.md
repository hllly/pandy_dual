# online_velocity_scaler

**在线速度缩放**：对输入轨迹实时降速，确保不触发**关节限幅/制动距离**；也可根据外部“危险距离”降速。

- 订阅：`~input_trajectory`（`JointTrajectory`），`/joint_states`，`~hazard_distance`（`std_msgs/Float64`，可选，单位 m，越小越危险）。
- 发布：`/<pkg>/trajectory`（缩放后的 `JointTrajectory`）。
- 参数：
  - `vel_limit/acc_limit`（用于制动距离评估），`min_scale`（最低缩放，默认 0.1），`safe_dist`（危险距离安全阈值，默认 0.2m）。
