# adrc_eso_controller

关节空间控制节点 `adrc_eso_controller`：
- 订阅：`/joint_states` 与 `~joint_target`（`trajectory_msgs/JointTrajectory`，以最后一个点作为目标）。
- 发布：`/adrc_eso_controller/torque_cmd`（`std_msgs/Float64MultiArray`）。
- 服务：`~estop`、`~hold_current`。

## 构建
```bash
cd ~/ros2_ws/src
# 将本包放到 src 目录
cd .. && colcon build --packages-select adrc_eso_controller
source install/setup.bash
```

## 运行
```bash
ros2 launch adrc_eso_controller controller.launch.py
# 示例目标
ros2 topic pub --once /adrc_eso_controller/joint_target trajectory_msgs/JointTrajectory "
joint_names: ['joint1','joint2','joint3','joint4','joint5','joint6']
points:
- positions: [0.0,-0.5,1.0,0.0,0.5,0.0]"
```

## 参数
详见 `config/params.yaml` 及节点源码中的控制器配置。

### 控制方法
每个关节使用二阶扩张状态观测器（ESO）的 ADRC：
- ESO（离散）：
  - \(\dot z_1 = z_2 - \beta_1 (z_1 - q)\)
  - \(\dot z_2 = z_3 - \beta_2 (z_1 - q) + b_0 u\)
  - \(\dot z_3 = -\beta_3 (z_1 - q)\)，其中 \(\beta_1=3\omega_0,\;\beta_2=3\omega_0^2,\;\beta_3=\omega_0^3\)
- 控制律：\(u = [\ddot q_d + K_d(\dot q_d - \hat z_2) + K_p(q_d - \hat z_1) - \hat z_3]/b_0\)
- 力矩输出：\(\tau = M u + C + G + B\dot q\)

关键参数：`w0`（带宽）、`b0`（输入增益）、`kp_adrc`、`kd_adrc`。
