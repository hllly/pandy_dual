# ibvs_pbvs_handeye

**IBVS / PBVS 视觉伺服 + 手眼标定（C++，ROS 2）**  
- ArUco 检测（OpenCV）→ 姿态估计（PnP）  
- **IBVS**：点特征交互矩阵 + 伪逆最小二乘，输出相机速度  
- **PBVS**：当前与期望位姿的李代数误差，输出相机速度  
- **手眼标定（Eye-in-Hand）**：OpenCV `calibrateHandEye`（Tsai）  
- 支持：发布 **末端笛卡尔速度**（`geometry_msgs/TwistStamped`），可选 **关节速度**（KDL 雅可比）

> 适配 Intel® RealSense™ D405（或任意相机），订阅相机图像与 CameraInfo 即可。

## 依赖
```bash
sudo apt install \
  ros-$ROS_DISTRO-rclcpp ros-$ROS_DISTRO-tf2-ros ros-$ROS_DISTRO-tf2-geometry-msgs \
  ros-$ROS_DISTRO-image-transport ros-$ROS_DISTRO-cv-bridge \
  ros-$ROS_DISTRO-kdl-parser ros-$ROS_DISTRO-orocos-kdl ros-$ROS_DISTRO-urdf \
  libopencv-dev libeigen3-dev
```

## 构建
```bash
cd ~/ros2_ws/src
# 将该包拷贝/解压到此处
cd .. && colcon build --packages-select ibvs_pbvs_handeye
source install/setup.bash
```

## 运行：手眼标定
> 确保 TF 有 `base_link -> tool0`，并把一个 ArUco 标记板放在视野内。移动机械臂从多个姿态拍摄标记（至少 8 组）。
```bash
ros2 launch ibvs_pbvs_handeye handeye.launch.py
# 每次稳定后调用一次采样：
ros2 service call /handeye_node/capture std_srvs/srv/Trigger {}
# 采够后：
ros2 service call /handeye_node/calibrate std_srvs/srv/Trigger {}
# 结果默认写到 handeye_result.yaml（包含 tx,ty,tz,rx,ry,rz, 角轴制）
```

## 运行：伺服（IBVS/PBVS）
```bash
# 1) 把 handeye_result.yaml 路径写入 config/vs.yaml 的 handeye_yaml
# 2) 设置你希望的目标（在相机坐标系下）desired_pose_cam_frame
ros2 launch ibvs_pbvs_handeye vs.launch.py
# 输出：
# /ibvs_pbvs_node/ee_velocity_cmd (TwistStamped, frame_id=base_link)
# 可选：/ibvs_pbvs_node/joint_velocity_cmd (Float64MultiArray)
```
- 切换模式：`mode: "IBVS"` 或 `"PBVS"`。
- IBVS 使用目标位姿去生成**期望图像点**；PBVS 直接用位姿误差。  
- 将 `ee_velocity_cmd` 送入你的速度控制器或 MoveIt Servo 即可执行。

## 参数
见 `config/vs.yaml` 与 `config/handeye.yaml`，主要包含：
- 相机话题、ArUco 字典与尺寸、目标 ID  
- 机械臂 `base_link`/`ee_link` 名称、`robot_description`（若启用关节速度）  
- **手眼外参** YAML 路径（eye-in-hand：^eT_c）  
- 伺服增益 `lambda` / `lambda_rot`、目标位姿 `desired_pose_cam_frame`（tx,ty,tz,rx,ry,rz）

## 注意
- OpenCV ArUco 的 `estimatePoseSingleMarkers` 需相机内参；D405 可用 IR 或彩色相机，确保相机已标定并发布 `CameraInfo`。
- KDL 映射到关节速度的实现做了简化（默认雅可比在 `base_link` 表达），若你需要严格的坐标一致性，可按需求调整变换。  
- 伺服控制需配合下层速度/力矩控制器使用，建议加安全速度/加速度限制。

