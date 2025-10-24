# pandy_dual_arm_ws（完善版，可直接替换原工作区）

## 组成
- `pandy_dual_arm_msgs`：DualArmMove.action
- `pandy_dual_arm_orchestrator`：编排器（时间对齐、全局速度限幅、安全减速、超时回滚、反馈）
- `pandy_dual_arm_safety`：`zone_guard`（末端距离减速）+ `ft_guard`（力/力矩急停）
- `pandy_dual_arm_scenarios`：交接/对拧/协搬（YAML 驱动）
- `pandy_dual_arm_bringup`：`dual_arm_from_user.launch.py` + `dual_arm_all_in_one.launch.py`
- `pandy_dual_arm_moveit`：`srdf_gen` + `aggregator.launch.py`（从 YAML 生成 both_arms SRDF）
- `pandy_dual_arm_sim`：Ignition Gazebo 启动桩（替换成真实 URDF/插件即可）
- `config/`：全局限速模板；`tools/`：录包脚本；`tests/`：冒烟测试；CI 模板

## 快速开始
```bash
cd pandy_dual_arm_ws
rosdep install --from-paths src -y --ignore-src
colcon build --symlink-install
source install/setup.bash
```

### 一键拉起（把你的单臂 launch 跑两套 + 编排器 + 安全 + MoveIt 聚合 + 一个场景）
```bash
ros2 launch pandy_dual_arm_bringup dual_arm_all_in_one.launch.py \
  user_bringup_pkg:=<你的单臂包> user_bringup_file:=<你的单臂launch.py> \
  left_params:=/ABS/left.yaml right_params:=/ABS/right.yaml \
  moveit_params:=$(ros2 pkg prefix pandy_dual_arm_moveit)/share/pandy_dual_arm_moveit/config/both_arms_params.yaml \
  safety_config:=$(ros2 pkg prefix pandy_dual_arm_safety)/share/pandy_dual_arm_safety/config/safety.yaml \
  scenario:=handover scenario_config:=$(ros2 pkg prefix pandy_dual_arm_scenarios)/share/pandy_dual_arm_scenarios/config/handover.yaml
```

### 你只需要在 YAML 里修改
- 左右臂**关节名**、末端/基座 link、**硬件端口/Node-ID**、控制器名与话题名
- 安全阈值（末端最小距离、FT 阈值）、需要停止的控制器列表
- 场景模板里的关键点序列
