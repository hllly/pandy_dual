# sliding_mode_controller

关节空间控制节点 `sliding_mode_controller`：
- 订阅：`/joint_states` 与 `~joint_target`（`trajectory_msgs/JointTrajectory`，使用最后一个点）。
- 发布：`/sliding_mode_controller/torque_cmd`（`std_msgs/Float64MultiArray`）。
- 服务：`~estop`、`~hold_current`。

## 构建
```bash
cd ~/ros2_ws/src
# 将本包放入 src 目录
cd .. && colcon build --packages-select sliding_mode_controller
source install/setup.bash
```

## 运行
```bash
ros2 launch sliding_mode_controller controller.launch.py
# 示例目标
ros2 topic pub --once /sliding_mode_controller/joint_target trajectory_msgs/JointTrajectory "
joint_names: ['joint1','joint2','joint3','joint4','joint5','joint6']
points:
- positions: [0.0,-0.5,1.0,0.0,0.5,0.0]"
```

## 参数
更多细节可参阅 `config/params.yaml` 及源码。

### 控制原理
- 滑模面：\(s = (\dot q-\dot q_d) + \Lambda (q-q_d)\)
- 参考加速度：\(\ddot q_{\text{ref}} = \ddot q_d - \Lambda (\dot q-\dot q_d) + a_{sw}\)
  - 传统滑模：\(a_{sw} = -K_s\,\text{sat}(s/\phi)\)
  - Super-Twisting（STA）：\(a_{sw} = -k_1 \sqrt{|s|}\,\text{sgn}(s) + u_2,\; \dot u_2 = -k_2\,\text{sgn}(s)\)

参数：`mode` 取 `"SMC"` 或 `"STA"`，并配置 `lambda`、`ks`/`phi` 或 `k1_sta`/`k2_sta`。
