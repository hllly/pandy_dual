# nullspace_redundancy_controller

**冗余分解 / 零空间投影**：主任务由任务空间 PD 实现，零空间内叠加**姿态保持**与**避障**（基于任务空间斥力势场）。  
- 投影：动态一致 `N = I − J^# J`，`J^# = M^{-1} Jᵀ (J M^{-1} Jᵀ)^{-1}`  
- 力矩：`τ = Jᵀ F_task + Nᵀ τ_null + G + B_v q̇`

参数：`Kp/Kd`、`kp_posture/kd_posture`、`obs_center/obs_radius/obs_gain`
