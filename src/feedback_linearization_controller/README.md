# feedback_linearization_controller

关节空间控制节点 `feedback_linearization_controller`：
- 订阅：`/joint_states` 与 `~joint_target`（`trajectory_msgs/JointTrajectory`，取最后一个点为目标）。
- 发布：`/feedback_linearization_controller/torque_cmd`（`std_msgs/Float64MultiArray`）。
- 服务：`~estop`、`~hold_current`。

## 构建
```bash
cd ~/ros2_ws/src
# 将本包放入 src 目录
cd .. && colcon build --packages-select feedback_linearization_controller
source install/setup.bash
```

## 运行
```bash
ros2 launch feedback_linearization_controller controller.launch.py
# 示例命令
ros2 topic pub --once /feedback_linearization_controller/joint_target trajectory_msgs/JointTrajectory "
joint_names: ['joint1','joint2','joint3','joint4','joint5','joint6']
points:
- positions: [0.0,-0.5,1.0,0.0,0.5,0.0]"
```

## 参数
详细配置请参考 `config/params.yaml` 以及节点源码。

### 控制原理
计算力矩控制律：
\(\tau = M(q)\,\ddot q_{\text{ref}} + C(q,\dot q) + G(q) + B\dot q\)，其中
\(\ddot q_{\text{ref}} = \ddot q_d + \alpha (K_p e + K_d \dot e + K_i \int e)\)。

- `ff_alpha`：外环（PD/PI）加速度的缩放系数。
- `viscous`：对角线粘性摩擦系数（单位 Nm·s/rad）。
