# wbc_qp_controller

**WBC / WBOSC（QP 控制）**（无接触约束的简化实现）：  
最小化  
\(\tfrac12\|J q̈ - ẍ^*\|^2 + \tfrac12 w_{\text{post}} \|q̈ - q̈_{\text{post}}\|^2 + \tfrac12 w_\tau \|\tau\|^2\)，  
满足动力学 \(\tau = M q̈ + C + G\)。用**投影梯度**快速近似求解，并对 `q̈/τ` 做盒约束与饱和。

订阅：`/joint_states`、`~target_pose`、`~posture_target`  
发布：`/<pkg>/torque_cmd`
