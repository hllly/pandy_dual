# koopman_learner

**Koopman / EDMD 学习**（默认启用；可选用控制输入 `u=τ`）  
- 字典 `φ(x)`：包含线性、二次项与 `sin/cos(q)`（可配置）。
- 最小二乘求解 `z_{k+1} ≈ A z_k + B u_k`，并提供一步预测 `x̂_{k+1}`（通过线性最小二乘 `C` 将 lift 反投影）。
- 发布：`~predict`（下一步预测 `q,q̇`）；服务：`~save_yaml`。

订阅：`/joint_states`、`~tau_in`（可选，`Float64MultiArray`）。
