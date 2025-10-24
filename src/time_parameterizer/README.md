# time_parameterizer

**路径时间参数化（在线，TOTG 风格）**：
- 输入：只包含 `positions` 的关节路径（`~path` 话题，`trajectory_msgs/JointTrajectory`）。
- 输出：补齐 `velocities/accelerations` 和时间戳的平滑轨迹（发布到 `/<pkg>/trajectory`）。
- 算法：对每条关节曲线做**前向速度限制传播**与**后向加速度传播**（类似 TOTG/Ruckig 思路，简化实现），满足 `vel/acc/jerk` 限制。

参数：`vel_limit/acc_limit/jerk_limit`、`dt`。
