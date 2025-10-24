# invdyn_pd_ruckig

**逆动力学前馈 + PD + Ruckig** 的 ROS 2 实现，包含：

- 独立节点：订阅 `JointTrajectory` 或 `FollowJointTrajectory`（Action），多段逐段跟随；提供 `~estop` / `~resume`。
- **ros2_control 控制器插件**：努力（effort）接口控制，内置 `FollowJointTrajectory` Action，适配 MoveIt。

> 需要 URDF 提供惯性参数，并通过 `robot_state_publisher` 注入 `robot_description`。

## 依赖安装（Ubuntu 示例）
```bash
sudo apt install ros-${ROS_DISTRO}-orocos-kdl ros-${ROS_DISTRO}-kdl-parser ros-${ROS_DISTRO}-urdf                  ros-${ROS_DISTRO}-ruckig ros-${ROS_DISTRO}-control-msgs                  ros-${ROS_DISTRO}-controller-interface ros-${ROS_DISTRO}-hardware-interface                  ros-${ROS_DISTRO}-pluginlib
```

## 构建
```bash
cd ~/ros2_ws/src
cp -r <this>/invdyn_pd_ruckig .
cd .. && colcon build --packages-select invdyn_pd_ruckig
source install/setup.bash
```

## 运行（独立节点）
确保 `robot_state_publisher` 正常发布 `robot_description`；然后：
```bash
ros2 launch invdyn_pd_ruckig invdyn_node.launch.py
# 发送多段轨迹（末点为子目标）：
ros2 topic pub --once /joint_trajectory trajectory_msgs/JointTrajectory "joint_names: ['joint1','joint2','joint3','joint4','joint5','joint6']
points:
- positions: [0, -0.5, 0.8, 0, 0.5, 0]
- positions: [0.3, -0.2, 1.1, 0.1, 0.2, -0.1]
"
# 急停/恢复：
ros2 service call /invdyn_pd_ruckig_node/estop std_srvs/srv/Trigger {}
ros2 service call /invdyn_pd_ruckig_node/resume std_srvs/srv/Trigger {}
```

## 运行（ros2_control 插件）
你的硬件应暴露 **position/velocity** 状态与 **effort** 指令接口。示例：
```bash
ros2 launch invdyn_pd_ruckig invdyn_controller.launch.py
# MoveIt 会使用 FollowJointTrajectory Action: /invdyn_controller/follow_joint_trajectory
```
如果你已有 `controller_manager` 与硬件驱动，在其 YAML 中加入：
```yaml
controller_manager:
  ros__parameters:
    invdyn_controller:
      type: invdyn_pd_ruckig/Controller
```
并在 `invdyn_controller` 名字空间下填入本包中的参数（kp/kd/limits 等）。

## 设计说明
- **多段跟随**：将 `JointTrajectory.points` 逐点作为“子目标”喂给 Ruckig；每段完成自动推进。
- **急停**：把“当前位置 + 零速度/加速度”作为新目标，Ruckig 自动生成制动轨迹；`resume` 后继续处理剩余航点。
- **兼容 MoveIt**：插件内置 `FollowJointTrajectory` Action；节点版本同样提供该 Action（命名空间 `~` 下）。

## 接入提示
- 若关节名顺序不同，代码按名称自动对齐。  
- 力矩输出有饱和；仍建议在硬件侧设置二次限幅与安全回退。  
- 对柔顺/接触任务，建议切换阻抗控制器（可在此包基础上扩展）。
