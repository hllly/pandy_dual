# time_opt_bangbang_planner

**时间最优 PTP（Bang–Bang / PMP）**：在 `|v|<=v_max, |a|<=a_max` 下，给出每个关节的**三角/梯形速度**剖面，并按最大用时**同步**所有关节。

- 订阅：`/joint_states`、`~goal`（`Float64MultiArray`）。
- 发布：`/<pkg>/trajectory`（`JointTrajectory`）。
- 参数：`vel_limit/acc_limit`、`dt`。

> 若你还需 jerk 限制，请改用 `jerk_scurve_planner` 或把 jerk 限制配置告诉我，我可以在这里加入 7 段 S 曲线。
