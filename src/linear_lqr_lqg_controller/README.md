# linear_lqr_lqg_controller

- 订阅：`/joint_states`、`~joint_target`（`trajectory_msgs/JointTrajectory`，仅取最后一个点）。
- 发布：`/linear_lqr_lqg_controller/torque_cmd`（`std_msgs/Float64MultiArray`）。
- 服务：`~estop`、`~hold_current`。
- 若提供 URDF 则使用 KDL 动力学；否则退化为单位惯量模型。

## 构建
```bash
cd ~/ros2_ws/src
# 将本包放入 src 目录
cd .. && colcon build --packages-select linear_lqr_lqg_controller
source install/setup.bash
```

## 运行
```bash
ros2 launch linear_lqr_lqg_controller controller.launch.py
ros2 topic pub --once /linear_lqr_lqg_controller/joint_target trajectory_msgs/JointTrajectory "
joint_names: ['joint1','joint2','joint3','joint4','joint5','joint6']
points:
- positions: [0.0,-0.5,1.0,0.0,0.5,0.0]"
```

## 说明
- 状态定义：\(x=[q;\dot q]\)，控制量 \(u=\ddot q_{\text{ref}}\)（期望关节加速度）。
- LQG：可选的离散卡尔曼滤波器，用于在只有位置测量时估计速度。
- 力矩映射：\(\tau = M u + C + G + \text{viscous}\cdot\dot q\)。
