# nmpc_cbf_controller

**NMPC + CBF 安全层（C++，ROS 2）**  
- 关节空间 **NMPC**：默认实现为**有限时域 LQR**（积分器模型 \(x_{k+1}=x_k+\Delta t u_k\)）在线求解，提供 **acados** 后端编译开关（`-DUSE_ACADOS=ON`）以替换为真·NMPC。  
- **CBF**（Control Barrier Function）安全层：将名义控制 \(u_{\text{nom}}\) 投影到满足 **关节位置极限 CBF** 与 **速度硬约束** 的可行域中。  
- 目标：支持**关节目标**（`JointTrajectory` 最后一段 / `JointState`）与**位姿目标**（通过雅可比**解析速度法**生成关节参考）。  
- 输出：发布关节速度命令（`/nmpc_cbf/qdot_cmd`）。

> 默认不依赖 acados，开箱即可编译。若你已安装 acados，可在 CMake 打开 `USE_ACADOS` 并在 `ACADOS_INSTALL_DIR` 下链接你的 OCP 代码。

## 依赖
```bash
sudo apt install \
  ros-$ROS_DISTRO-rclcpp ros-$ROS_DISTRO-kdl-parser ros-$ROS_DISTRO-orocos-kdl ros-$ROS_DISTRO-urdf \
  ros-$ROS_DISTRO-sensor-msgs ros-$ROS_DISTRO-geometry-msgs ros-$ROS_DISTRO-std-msgs ros-$ROS_DISTRO-std-srvs \
  ros-$ROS_DISTRO-trajectory-msgs libeigen3-dev
```

## 构建
```bash
cd ~/ros2_ws/src
# 放入本包
cd .. && colcon build --packages-select nmpc_cbf_controller
source install/setup.bash
```

## 运行
```bash
ros2 launch nmpc_cbf_controller nmpc_cbf.launch.py
# 发布关节轨迹目标（以最后一个点为目标位姿）
ros2 topic pub --once /joint_trajectory trajectory_msgs/JointTrajectory "
joint_names: ['joint1','joint2','joint3','joint4','joint5','joint6']
points:
- positions: [0.0, -0.4, 0.8, 0.0, 0.6, 0.0]"
# 或发布末端位姿目标（生成解析速度参考）
ros2 topic pub --once /nmpc_cbf_node/pose_target geometry_msgs/PoseStamped "
header:{frame_id:'base_link'}
pose:{position:{x:0.05,y:0.0,z:0.0}, orientation:{x:0,y:0,z:0,w:1}}"
```

## 参数
见 `config/params.yaml`：
- `horizon_N`、`dt`、`weights.q/qf/r`：时域与代价权重
- `limits.q_min/q_max`：**CBF 软约束**的关节极限（通过 \( \dot q \ge -\alpha(q-q_{\min}) \) 与 \( -\dot q \ge -\alpha(q_{\max}-q) \) 实现）
- `limits.u_min/u_max`：**硬约束**的关节速度上下限（在投影时进行盒约束裁剪）
- `cbf_alpha`：CBF class-\(\mathcal{K}\) 系数，越大越保守（越靠近限位时速度越被收紧）

## 工作流程
1. 读取关节状态 `q`，根据**关节/位姿目标**构造参考 \(x_r\)。  
2. **LQR** 计算名义关节速度 \(u_{\text{nom}}\)。  
3. **CBF 投影**：对每个关节构造半空间
   \[
     \begin{aligned}
       \dot q_i &\ge -\alpha (q_i - q^{\min}_i),\\
      -\dot q_i &\ge -\alpha (q^{\max}_i - q_i),
     \end{aligned}
   \]
   以及速度盒约束 \(u^{\min}\le u \le u^{\max}\)。  
   通过**循环投影**把 \(u_{\text{nom}}\) 投影到可行域（等价于解最小二乘 QP）。  
4. 发布 `/nmpc_cbf/qdot_cmd`。

## acados 后端（可选）
- 在 `CMakeLists.txt` 打开 `USE_ACADOS=ON`，并设置环境变量 `ACADOS_INSTALL_DIR` 指向安装目录。  
- 你可以在此基础上替换 `src/core.cpp` 中的 LQR 为调用你生成的 acados OCP **step**（保持接口：输入 `x`、`x_ref`，返回 `u0`）。

## 注意
- 该实现以**关节速度控制**为接口，便于 CBF 封装；如果你的下层是力矩控制，可在外层加速度/力矩控制器上层叠加 CBF 速度限制。  
- 解析速度位姿目标使用雅可比伪逆做“期望关节参考”的快捷生成，适合作为演示和初版，实际部署建议配合稳健 IK/采样生成参考轨迹。

## 扩展
- 引入**自碰撞/障碍距离 CBF**：将最近距离 \(d(q)\) 写成 \(h(q)=d(q)-d_{\min}\) 并对 \(\dot h \ge -\alpha h\) 线性化叠加到半空间集合。  
- 把投影器替换为 OSQP/qpOASES 等 QP 求解器以获得更强鲁棒性与软硬约束处理能力。

