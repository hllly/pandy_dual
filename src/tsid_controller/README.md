# tsid_controller

**TSID（任务空间逆动力学）**：按优先级堆叠任务，先求解主任务的 `q̈`，再在其**零空间**中叠加次级任务（如姿态），最后用 `τ = M q̈ + C + G` 输出。  
- 主任务：`J q̈ ≈ ẍ* + J̇ q̇`（`ẍ* = Kp·e − Kd·ẋ`）用加权最小二乘求解；
- 次任务：动态一致零空间投影 `N = I − J^# J`，其中 `J^# = M^{-1} Jᵀ (J M^{-1} Jᵀ)^{-1}`。

订阅：`/joint_states`、`~target_pose`、`~posture_target`  
发布：`/<pkg>/torque_cmd`
