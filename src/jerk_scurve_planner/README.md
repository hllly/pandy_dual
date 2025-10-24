# jerk_scurve_planner

**点到点（PTP）轨迹生成**：提供两种模式
1. **最小抖动（Minimum-Jerk）五次多项式**（默认）：给定起止 `q, q̇, q̈`（默认 0），生成平滑轨迹；
2. **近似 S 曲线（jerk/acc/vel 限制）**：离散积分法在 jerk/acc/vel 限制内逼近 S 曲线。

## 话题/服务
- 订阅：`/joint_states`（当前 `q` 作为起点），`~goal`（`std_msgs/Float64MultiArray` 目标 `q`）。
- 发布：`/<pkg>/trajectory`（`trajectory_msgs/JointTrajectory`）。
- 服务：`~mode_minjerk`（切换到最小抖动），`~mode_scurve`（切换到 S 曲线）。

## 参数
- `dt`、`joint_names`、`vel_limit/acc_limit/jerk_limit`
- `poly_duration`（最小抖动总时长，默认 3.0s）
