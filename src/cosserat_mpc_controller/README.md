# cosserat_mpc_controller

**Cosserat 杆（软体连续体）控制**  
- 模型：分段常曲率（PCC）/ 非恒曲率数值积分（这里每段恒曲率，段间可不同）。
- 控制：一拍 MPC（线性化 + Tikhonov）在**曲率率**空间 `u = dκ/dt` 求解；并提供基于 `~meas_kappa` 的**简单观测器**。  
- 输出：`kappa_cmd`（2N 维，按 `[ky_1..ky_N, kz_1..kz_N]`），以及 `tip_pose/shape` 方便可视化。

## 话题
- 订阅：
  - `target_pose`（`geometry_msgs/PoseStamped`）
  - `meas_kappa`（`std_msgs/Float64MultiArray`，长度 `2N`，可选）
- 发布：
  - `kappa_cmd`（`Float64MultiArray`）
  - `tip_pose`（`PoseStamped`）
  - `shape`（`PoseArray`）
- 服务：`hold_current`（将当前末端位姿设为目标）

## 关键参数
见 `config/params.yaml`：`seg_N, length, kappa_limit, u_rate_limit, w_pos/w_rot, lambda_reg, obs_alpha`。
