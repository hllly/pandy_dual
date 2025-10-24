# robust_dob_loopshaping_controller

**H∞/μ 综合启发的“回路整形 + 扰动观测器（DOB）”**  
- 内环在加速度域工作：以 PD 生成 `v= q̈_ref`，映射到 `τ_nom = M v + C + G + B_v q̇`。  
- 估计实际加速度 `a_meas`（速度差分 + 低通），估算总扰动 `d = M (a_meas - v)`；经 **二阶巴特沃斯 Q 滤波**（`q_filter_hz`）后用于**前馈抵消**：`τ = τ_nom - Q(d)`。  
- 高频滚降通过 `q_filter_hz` 与加速度 LPF `accel_alpha` 共同实现，效果等价于 H∞/μ 的高频权值整形。

**关键参数**：
- `kp/kd`：外环 PD；`q_filter_hz`：DOB Q 滤波器截止；`accel_alpha`：加速度估计 LPF；
- `viscous/torque_limit`。
