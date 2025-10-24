# nmpc_tube_mpc_controller

- 订阅：`/joint_states`、`~joint_target`（`trajectory_msgs/JointTrajectory`，仅取最后一个点）。
- 发布：`/nmpc_tube_mpc_controller/torque_cmd`（`std_msgs/Float64MultiArray`）。
- 服务：`~estop`、`~hold_current`。
- 有 URDF 时使用 KDL 动力学，否则退化为单位惯量模型。

## 构建
```bash
cd ~/ros2_ws/src
# 将本包放入 src 目录
cd .. && colcon build --packages-select nmpc_tube_mpc_controller
source install/setup.bash
```

## 运行
```bash
ros2 launch nmpc_tube_mpc_controller controller.launch.py
ros2 topic pub --once /nmpc_tube_mpc_controller/joint_target trajectory_msgs/JointTrajectory "
joint_names: ['joint1','joint2','joint3','joint4','joint5','joint6']
points:
- positions: [0.0,-0.5,1.0,0.0,0.5,0.0]"
```

## 说明
- 名义轨迹使用投影梯度法求解 NMPC，外加局部 LQR 管状反馈实现约束收紧。
- 参数 `tube_radius` 用于收缩 \(q/\dot q\) 边界，提高鲁棒性。
