# shape_sensing_closedloop

**形状感知闭环**（FBG/电阻阵列/视觉）  
- 传感融合：`kappa = H * s`（`H` 在 `params.yaml` 中给出，维度 `2N x M`）。默认用单位近似。  
- 视觉校正：利用末端位姿误差的雅可比近似 `Jᵀ e` 对曲率做微调（比例 `beta_vision`）。  
- 发布：`kappa_est`、`tip_pose`、`shape`（`PoseArray`）。

## 话题
- 订阅：
  - `fbg_strain`、`resistive_grid`（`Float64MultiArray`，长度 `M`）
  - `vision_tip`（`PoseStamped`，可选）
- 发布：
  - `kappa_est`（`Float64MultiArray`，2N）
  - `tip_pose`（`PoseStamped`）
  - `shape`（`PoseArray`）

## 参数
- `seg_N, length`，融合系数 `alpha_fuse`，视觉修正 `beta_vision`，校准矩阵 `H(2N×M)` 与测量维度 `M=meas_dim`。
