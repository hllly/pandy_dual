# sampling_mppi_controller

- 订阅：`/joint_states`、`~joint_target`（`trajectory_msgs/JointTrajectory`，仅使用最后一个轨迹点）。
- 发布：`/sampling_mppi_controller/torque_cmd`（`std_msgs/Float64MultiArray`）。
- 服务：`~estop`、`~hold_current`。
- 若 URDF 可用则调用 KDL 动力学；否则退化为单位惯量近似。

## 构建
```bash
cd ~/ros2_ws/src
# 将本包放入 src 目录
cd .. && colcon build --packages-select sampling_mppi_controller
source install/setup.bash
```

## 运行示例
```bash
ros2 launch sampling_mppi_controller controller.launch.py
ros2 topic pub --once /sampling_mppi_controller/joint_target trajectory_msgs/JointTrajectory "
joint_names: ['joint1','joint2','joint3','joint4','joint5','joint6']
points:
- positions: [0.0,-0.5,1.0,0.0,0.5,0.0]"
```

## 提示
- 采样式 MPPI（模型预测控制）使用高斯探索，基于温度参数 `lambda` 的 softmin 加权。
- 关键参数：预测时域 `N`、采样次数 `K`、噪声标准差 `sigma`。
