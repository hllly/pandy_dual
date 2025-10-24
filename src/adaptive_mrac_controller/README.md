# adaptive_mrac_controller

**MRAC/自适应逆（C++/ROS 2）**  
- 外环：Slotine-Li 风格，设 `dq_r = dq_d - Λ (q - q_d)`，`s = dq - dq_r`  
- 控制：`τ = M v + C + G + \hat F_v dq + \hat F_c sgn(dq) + \hat τ_0`，其中
  `v = q̈_d + K_d(q̇_d−q̇) + K_p(q_d−q)`  
- 估计量更新：`\dot{\hat θ} = - Γ φ s − leak·\hat θ`（逐关节，带投影）

**参数**（`config/params.yaml` 可改）：
- `kp/kd`、`lambda`；
- 自适应增益 `gamma_fv/gamma_fc/gamma_tau0`、泄漏 `leak`、投影上界 `max_*`；
- `viscous/torque_limit`。
