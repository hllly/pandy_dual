# economic_mpc_controller

- 订阅：`/joint_states`、`~joint_target`（`trajectory_msgs/JointTrajectory`，仅取最后一点）。
- 发布：`/economic_mpc_controller/torque_cmd`（`std_msgs/Float64MultiArray`）。
- 服务：`~estop`、`~hold_current`。
- 如果存在 URDF 则使用 KDL 动力学，否则退化为单位惯量模型。

## 构建
```bash
cd ~/ros2_ws/src
# 将本包放入 src 目录
cd .. && colcon build --packages-select economic_mpc_controller
source install/setup.bash
```

## 运行
```bash
ros2 launch economic_mpc_controller controller.launch.py
ros2 topic pub --once /economic_mpc_controller/joint_target trajectory_msgs/JointTrajectory "
joint_names: ['joint1','joint2','joint3','joint4','joint5','joint6']
points:
- positions: [0.0,-0.5,1.0,0.0,0.5,0.0]"
```

## 说明
- 经济型代价函数同时考虑跟踪与能耗：\(J = w_{\text{track}}\lVert e\rVert^2 + w_{\text{energy}}\lVert \tau\rVert^2 + w_{\text{smooth}}\lVert \Delta u\rVert^2\)。
- 代价中会使用当前 \(M,C,G\) 估计能耗；即使无 URDF，仍可回退到单位模型继续运行。
