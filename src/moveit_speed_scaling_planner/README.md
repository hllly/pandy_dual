# moveit_speed_scaling_planner

**MoveIt2 规划 + 在线速度缩放（避障/限速）**：
- 使用 MoveGroupInterface 规划（OMPL/STOMP/Pilz 等按你的 MoveIt 配置决定）。
- 用 **TimeOptimalTrajectoryGeneration (TOTG)** 做时间参数化。
- 执行时根据 **实时最近障碍距离** 动态缩放速度（0.0～1.0），接近障碍逐步降速，阈值内停下（保持点）。
- 通过 `FollowJointTrajectory` **滑窗流式**发送轨迹，随时可重发新窗口以在线改速。

> 需要现有 MoveIt2 配置（SRDF、controllers.yaml、规划场景等）和正在运行的 **joint_trajectory_controller** action 服务器。

## 依赖
```bash
sudo apt install \
  ros-$ROS_DISTRO-moveit-core \
  ros-$ROS_DISTRO-moveit-ros-planning \
  ros-$ROS_DISTRO-moveit-ros-planning-interface \
  ros-$ROS_DISTRO-moveit-msgs \
  ros-$ROS_DISTRO-planning-scene-monitor \
  ros-$ROS_DISTRO-control-msgs
```

## 构建
```bash
cd ~/ros2_ws/src
# 将本包放入 src
cd .. && colcon build --packages-select moveit_speed_scaling_planner
source install/setup.bash
```

## 运行
确认你的 MoveIt2 + 控制器已启动（例如 `move_group`、控制器管理器、joint_trajectory_controller）。然后：
```bash
ros2 launch moveit_speed_scaling_planner planner.launch.py
```
发送目标：
```bash
# 末端位姿目标（相对 base_frame，默认 world）
ros2 topic pub --once /moveit_speed_scaling_planner/pose_target geometry_msgs/PoseStamped "
header:{frame_id:'world'}
pose:{position:{x:0.4,y:0.0,z:0.3}, orientation:{x:0,y:0,z:0,w:1}}"

# 关节空间目标（按 name 对齐到规划组）
ros2 topic pub --once /moveit_speed_scaling_planner/joint_target sensor_msgs/JointState "
name: ['joint1','joint2','joint3','joint4','joint5','joint6']
position: [0.0,-0.5,1.0,0.0,0.5,0.0]"
```

## 在线速度缩放
- 节点通过 `planning_scene_monitor` 读取实时场景与当前状态，调用 **距离查询** 得到“机器人至世界最近距离 `d`”。
- 将 `d` 映射为 `scale ∈ [online_vmin, 1]`：
  - `d ≥ d_slow` → `scale = 1`（全速）  
  - `d_stop < d < d_slow` → 线性插值（越近越慢）  
  - `d ≤ d_stop` → `scale = 0`（保持当前位置）
- 每 `stream_dt` 生成一段**滑窗**轨迹，按照 `scale` 重新定时（`dt_scaled = dt / scale`，速度/加速度等比缩放）并通过 FJT 发送，实时生效。

调参在 `config/params.yaml`：
```yaml
online_vmin: 0.15   # 近障碍时的最低速度比例
d_slow: 0.20        # 开始降速的距离（米）
d_stop: 0.05        # 停止距离（米）
stream_dt: 0.02     # 滑窗更新时间（秒）
window_points: 50   # 每次发送的点数
```

## 服务
- `~stop`：暂停滑窗发送（保持当前）。  
- `~cancel`：停止并清空当前计划。

## 注意
- 本节点使用 **滑窗 + 目标预emption** 的方式控制 FJT；你的控制器应支持在执行中接受新的轨迹（`joint_trajectory_controller` 支持）。
- `distanceRobot` API 依赖 MoveIt2 的碰撞距离实现；若不可用，将回退为默认远距离（等效 `scale=1`）。
- 也可以把 `scale_debug` 输出给你的 UI/日志做监控。

## 扩展建议
- 替换 TOTG 为 **Ruckig** TimeParameterization 插件（在 MoveIt 配置里切换），继续保持此在线缩放器。  
- 将最小距离细化为 **接触链约束距离**（仅针对手/末端 link 计算距离），或在速度映射中加入**自碰撞距离**和**速度上限**的多约束最小化。  
- 与 **MoveIt Servo** 联动时，可将该缩放作为 `speed_scaling` 因子输出，应用于伺服速度指令。

