# spirgrip_controller

**SpiRobs 抓手：张力分配 + Cosserat-MPC + 形状观测（C++ / ROS 2）**

- **Cosserat（常应变近似）MPC**：状态为全局恒定曲率 `kappa=[kx,ky,kz]`，使用简化 GN 步进的 receding-horizon 代价最小化，跟踪**末端位姿**（位置+旋转向量）。
- **张力分配**：`M = A T`，`A` 由缆绳在截面圆上的半径与角度确定；解最小二乘 + 盒约束投影获得张力（支持 `T_min/T_max`）。
- **形状观测**：Luenberger 风格的观测器，利用（可选）**测得末端位姿**对 `kappa` 做校正；同时输出中心线 `Path` 与 `Marker`。

> 首版默认**常曲率**（常应变）模型，已满足大多数抓手回合控制；若你需要**分段常曲率**或**全 Cosserat EI**，可在本框架下扩展（将 `kappa` 扩为多个段并把 `fk_constant_strain` 换成分段积累）。

## 依赖
```bash
sudo apt install \
  ros-$ROS_DISTRO-rclcpp ros-$ROS_DISTRO-geometry-msgs ros-$ROS_DISTRO-sensor-msgs \
  ros-$ROS_DISTRO-std-msgs ros-$ROS_DISTRO-std-srvs ros-$ROS_DISTRO-trajectory-msgs \
  ros-$ROS_DISTRO-nav-msgs ros-$ROS_DISTRO-visualization-msgs \
  libeigen3-dev
```

## 构建
```bash
cd ~/ros2_ws/src
# 将本包放入 src
cd .. && colcon build --packages-select spirgrip_controller
source install/setup.bash
```

## 运行
```bash
ros2 launch spirgrip_controller spir.launch.py
# 发送期望末端位姿（示例：向前 10 cm，对齐）
ros2 topic pub --once /spirgrip_controller/desired_tip geometry_msgs/PoseStamped "
header:{frame_id:'base_link'}
pose:{position:{x:0.00,y:0.00,z:0.10}, orientation:{x:0,y:0,z:0,w:1}}"
# （可选）发送测量末端位姿用于观测器校正
ros2 topic pub --once /spirgrip_controller/measured_tip geometry_msgs/PoseStamped "
header:{frame_id:'base_link'}
pose:{position:{x:0.00,y:0.00,z:0.10}, orientation:{x:0,y:0,z:0,w:1}}"
```

## 接口
- 输入：
  - `~/desired_tip` (`geometry_msgs/PoseStamped`)：期望末端位姿（位置 + 四元数）
  - `~/measured_tip` (`geometry_msgs/PoseStamped`)：可选，实测末端位姿（用于观测器）
- 输出：
  - `~/tension_cmd` (`std_msgs/Float64MultiArray`)：每根缆绳张力（N）
  - `~/shape` (`nav_msgs/Path`) 与 `~/shape_marker`（RViz）

## 参数（`config/params.yaml`）
- `num_tendons`、`radius`、`length`、`tendon_angles_deg`（缺省等角均布）
- `Bx/By/Bz`：弯曲/扭转刚度（用于 `M = [Bx*kx, By*ky, Bz*kz]`）
- `T_min/T_max`：张力上下限（防止松弛/过载）
- `dt/mpc_horizon/mpc_iters` 与代价权重 `w_tip_pos/w_tip_rot/w_kappa/w_tension`
- `obs_gain`：观测器增益

## 说明与扩展
- 若抓手为**非对称**截面或存在**缆绳缠绕/螺旋**导致 `Mz` 耦合，可扩展 `tendon_mapping` 以在 `A(2,i)` 中加入扭矩耦合项（例如通过缠绕螺距计算）。
- 若需要**分段常曲率**：把 `State.kappa` 扩维为 `3×S`，`sample_shape`/`fk` 改为分段乘积即可；MPC 的决策变量变为每段曲率并可复用本 GN 框架。
- 张力求解目前采用**最小二乘 + 盒约束**快速投影，工程中可替换为 **OSQP**/**qpOASES** 以引入更多硬/软约束（如总张力、差分限制等）。
