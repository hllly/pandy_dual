# dyn_param_id

**惯量/摩擦辨识（在线 RLS + 离线存盘）**  
- 模型（逐关节简化）：  
  `τ ≈ (J_eff)·q̈ + (B_v)·q̇ + (B_c)·sgn(q̇) + b0 + C(q, q̇) + G(q)`  
  其中 `C,G` 用 KDL 计算并视作已知项，RLS 估计 `θ=[J_eff, B_v, B_c, b0]`。

- 订阅：`/joint_states`（读 `position/velocity/effort`），或参数 `torque_topic`（`std_msgs/Float64MultiArray`）。  
- 发布：
  - `~ff_torque`（根据当前 `q, q̇, q̈` 与估计参数输出的前馈力矩）
  - `~identified`（`Float64MultiArray`，拼接全部关节的 `[J,Bv,Bc,b0]`）
- 服务：`~reset`（重置 RLS）、`~freeze`（冻结/继续更新）、`~save_yaml`（保存到 `save_path`）。

参数：`dt`、`forgetting`（默认 0.995）、`P0`（初始协方差 1e4）、`enable_coulomb`。  
