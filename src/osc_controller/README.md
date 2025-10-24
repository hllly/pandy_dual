# osc_controller

**Operational Space Control (OSC)**：在任务空间直接控制加速度/力，使用
\(\Lambda=(J M^{-1} J^\top)^{-1}\) 与动态一致投影。  
- 任务力：`F* = Λ [ Kp·e + Kd·ė + J M^{-1}(C+G) − J̇ q̇ ]`  
- 力矩：`τ = Jᵀ F* + Nᵀ τ_post + G + B_v q̇`，其中 `N = I − Jᵀ M^{-1} Jᵀ Λ`（实现采用等价形式）。  
- 支持**姿态/关节姿态**的零空间从动。

订阅：`/joint_states`、`~target_pose`、`~posture_target`  
发布：`/<pkg>/torque_cmd`
