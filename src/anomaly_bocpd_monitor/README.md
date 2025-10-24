# anomaly_bocpd_monitor

**异常检测（残差 + BOCPD）**：生成残差并对每个通道运行**贝叶斯在线变点检测**（Adams & MacKay），输出**变点概率**与**异常分数**。

- 模式：
  - `mode=model`：用 KDL 模型生成力矩残差 `r = τ_meas − (M q̈ + C + G)`（`τ_meas` 来自 `~tau_topic`，`q̈` 用二阶差分估计）。
  - `mode=external`：外部模块提供 `~residual_in`，本包只做 BOCPD。
- 订阅：`/joint_states`、（可选）`~tau_topic` 或 `~residual_in`  
- 发布：`residual_out`、`cp_prob`（r=0 的概率）、`anomaly_score`（基于证据的启发式分数）
- 主要参数：`Rmax`、`lambda_h`、`mu0/kappa0/alpha0/beta0`、`residual_dim`。

> 想要更严格的似然（含已知噪声方差/多变量耦合）也可以升级到协方差自适应/多维 Student-t。
