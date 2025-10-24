# chomp_constrained_planner

**带约束规划（CHOMP 风格）**：在关节空间做平滑化与避障优化。障碍用**球体集合**近似（参数 `obstacles`），可扩展。

- 服务：`~plan`（`std_srvs/Trigger` 触发。起点=当前 `joint_states`，终点从 `~goal` 订阅得来）。
- 订阅：`/joint_states`、`~goal`（`Float64MultiArray`）。
- 发布：`/<pkg>/trajectory`（`JointTrajectory`）。

## 参数
- `num_waypoints`（离散点个数，默认 100）
- `smooth_weight`（二阶差分平滑项权重）
- `obs_weight`（障碍代价权重）
- `obstacles`: 列表，每项 `[x, y, z, radius, link_index]`；其中 `link_index` 表示用**第 k 关节位置**（简化示意）计算与障碍距离；若为 `-1` 则用末端关节。*这是无模型的近似示例，如需真实几何/最短距离，请给我 URDF/网格，我可替换为 FCL/SDF。*
