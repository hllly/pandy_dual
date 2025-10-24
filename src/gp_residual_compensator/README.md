# gp_residual_compensator

**高斯过程（GP）残差补偿**  
学习 `r(q,q̇,q̈)` 使 `τ ≈ τ_model + r`，其中 `τ_model = M q̈ + C + G + B_v q̇`（KDL 计算）。  
- 核：RBF，高斯噪声；滑动窗口训练（`max_points`），周期性重新分解 Cholesky。  
- 发布：`~tau_comp`（均值补偿）、`~uncertainty`（逐关节标准差）。

订阅：`/joint_states`（求 `q,q̇,q̈`）、`~tau_meas`（`Float64MultiArray`；若空则用 `joint_states.effort`）。
