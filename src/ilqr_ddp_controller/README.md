# ilqr_ddp_controller

- 订阅：`/joint_states`、`~joint_target`（`trajectory_msgs/JointTrajectory`，仅使用最后一个点）。
- 发布：`/ilqr_ddp_controller/torque_cmd`（`std_msgs/Float64MultiArray`）。
- 服务：`~estop`、`~hold_current`。
- 如果提供 URDF 则使用 KDL 动力学，否则退化为单位惯量模型。

## 构建
```bash
cd ~/ros2_ws/src
# 将本包放入 src 目录
cd .. && colcon build --packages-select ilqr_ddp_controller
source install/setup.bash
```

## 运行
```bash
ros2 launch ilqr_ddp_controller controller.launch.py
ros2 topic pub --once /ilqr_ddp_controller/joint_target trajectory_msgs/JointTrajectory "
joint_names: ['joint1','joint2','joint3','joint4','joint5','joint6']
points:
- positions: [0.0,-0.5,1.0,0.0,0.5,0.0]"
```

## 说明
- 在双积分器关节模型上执行 iLQR/DDP，有限时域并带线搜索。
- 在展开过程中通过裁剪保持 \(q\)、\(\dot q\)、\(u\) 不超出设定边界。
