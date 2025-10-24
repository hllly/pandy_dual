# backstepping_controller

关节空间控制节点 `backstepping_controller`：
- 订阅：`/joint_states` 与 `~joint_target`（`trajectory_msgs/JointTrajectory`，取最后一个点作为目标）。
- 发布：`/backstepping_controller/torque_cmd`（`std_msgs/Float64MultiArray`）。
- 服务：`~estop`、`~hold_current`。

## 构建
```bash
cd ~/ros2_ws/src
# 将本包放入 src 目录
cd .. && colcon build --packages-select backstepping_controller
source install/setup.bash
```

## 运行
```bash
ros2 launch backstepping_controller controller.launch.py
# 示例目标
ros2 topic pub --once /backstepping_controller/joint_target trajectory_msgs/JointTrajectory "
joint_names: ['joint1','joint2','joint3','joint4','joint5','joint6']
points:
- positions: [0.0,-0.5,1.0,0.0,0.5,0.0]"
```

## 参数
控制器细节可参考 `config/params.yaml` 与节点源码。

### 方法概述
基于 Lyapunov 设计的 Backstepping：
- \(z_1 = q - q_d\)，\(\alpha = \dot q_d - K_1 z_1\)，\(z_2 = \dot q - \alpha\)
- 指令加速度：\(v = \ddot q_d - K_1(\dot q - \dot q_d) - K_2 z_2\)
- 输出力矩：\(\tau = M v + C + G + B\dot q\)

参数 `k1`、`k2` 可设为标量或逐关节向量。
