# cartesian_impedance_admittance

**笛卡尔阻抗 + Admittance**（6 维对角增益）C++ 实现：
- 独立节点 `cart_imp_node`：订阅关节状态、外力/力矩、目标位姿 → 输出力矩；支持 `~estop`、`~hold_current`。
- `ros2_control` 控制器插件 `cartesian_impedance_admittance/Controller`：读 position/velocity，写 effort；内置同样逻辑与服务。

> 需要 URDF 含惯性；通过 `robot_state_publisher` 注入 `robot_description`。

## 依赖
```
sudo apt install ros-$ROS_DISTRO-orocos-kdl ros-$ROS_DISTRO-kdl-parser ros-$ROS_DISTRO-urdf                  ros-$ROS_DISTRO-controller-interface ros-$ROS_DISTRO-hardware-interface                  ros-$ROS_DISTRO-pluginlib ros-$ROS_DISTRO-geometry-msgs ros-$ROS_DISTRO-control-msgs
```

## 构建
```
cd ~/ros2_ws/src
# 将本包目录放入 src
cd .. && colcon build --packages-select cartesian_impedance_admittance
source install/setup.bash
```

## 运行（独立节点）
```
ros2 launch cartesian_impedance_admittance node.launch.py
# 设置目标位姿（frame 默认 base_link；也可在 YAML 中配置）
ros2 topic pub --once /cartesian_target geometry_msgs/PoseStamped "header: {frame_id: 'base_link'} 
pose: {position:{x:0.4,y:0.0,z:0.3}, orientation:{x:0,y:0,z:0,w:1}}"

# 发布外力（例如从六维力传感器流转过来）
ros2 topic pub /external_wrench geometry_msgs/WrenchStamped "wrench: {force:{x:0,y:0,z:-10}, torque:{x:0,y:0,z:0}}"
```

## 运行（ros2_control 插件）
```
ros2 launch cartesian_impedance_admittance controller.launch.py
# 外力话题：/cia_controller/external_wrench
# 服务：/cia_controller/estop, /cia_controller/hold_current
```

## 参数要点
- `impedance.*`：6D 刚度/阻尼（单位：N/m, N·s/m, Nm/rad, Nm·s/rad）。
- `admittance.*`：虚拟质量/阻尼/刚度（把外力积分为“位姿偏移”）。
- `limits.*`：误差、速度、外力、偏移的各向最大值，用于饱和保护。
- `nullspace.*`：关节姿态目标与增益（在 `N = I - J^T(JJ^T+λ²I)^{-1}J` 零空间内稳住姿态）。
- `torque_limit`：单关节力矩饱和（插件/节点一致）。

## 说明
- 末端速度通过 `J*qdot` 近似；精确 twist 可用 KDL Vel 求解器扩展。
- 外力 LPF 一阶 `tau=0.02s`，可在代码/参数中调整。
- 如需与 MoveIt Servo 联动，可把本节点输出改为 `joint_group_vel_controller` 或换成笛卡尔速度话题；当前为**力矩模式**。
