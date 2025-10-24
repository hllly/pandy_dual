# tendon_tension_allocator

**筋腱张力分配（欠驱动）**  
- 问题：给定目标 `y_des`（如“每段曲率向量拼接”或“末端需要的广义力”），求张力向量 `t` 满足 `A t ≈ y_des`。  
- 求解：最小化 `0.5‖A t − y‖² + 0.5 λ‖t‖²`，并满足 `t_min ≤ t ≤ t_max`（投影梯度法，轻量无第三方 QP）。

## 话题
- 订阅：`y_des`（`Float64MultiArray`，长度 `m`）
- 发布：`tension_cmd`（`Float64MultiArray`，长度 `n`）

## 参数
- `m, n`，边界 `tmin/tmax`，正则化 `reg`，步长/迭代 `step/iters`，以及映射矩阵 `A`（按行主序展平）。
