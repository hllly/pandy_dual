# pandy_dual_fullstack

集成 Pandy 的双臂平台的 ROS 2 全栈：涵盖硬件接口、单臂/双臂启动、动作编排、安全防护、主流高级控制与规划算法插件式实现，以及辅助工具和样例场景。目标是在统一的工作区内快速切换算法、验证双臂协同策略，并可平滑落地到实物硬件。

## 架构概览
- **硬件与接口层**：`pandy_hardware` 提供 ros2_control 硬件插件，`pandy_interfaces` 定义消息/服务，`pandy_tools` 与 `pandy_advanced` 提供安全管理、协议适配与高级执行器节点。
- **单臂基础栈**：`pandyarm_description`、`pandyarm_bringup`、`pandyarm_moveit_config`、`pandyarm_vision`、`pandyarm_ee_canopen` 构成单臂模型、驱动与感知的基线实现，可按 backend（原生 PandY 或 CiA‑402 CANopen）切换。
- **双臂协作层**：`pandy_dual_arm_bringup` 启动左右臂与控制器，`pandy_dual_arm_orchestrator` 通过 `DualArmMove.action` 同步轨迹，`pandy_dual_arm_safety` 发布速度缩放与力阈停机，`pandy_dual_arm_scenarios` 内置搬运、交接等示例。
- **双臂 MoveIt 与仿真**：`pandy_dual_arm_moveit` 的 `srdf_gen` 可从 YAML 生成双臂 SRDF 并由 `aggregator.launch.py` 拉起 MoveIt；`pandy_dual_arm_sim` 提供 Ignition Gazebo 启动桩，方便替换为真实 URDF/控制器。
- **控制与规划库**：`adaptive_mrac_controller`、`cartesian_impedance_admittance`、`tsid_controller`、`sampling_mppi_controller`、`nmpc_*`、`wbc_qp_controller` 等节点覆盖经典/自适应/优化/学习控制；`jerk_scurve_planner`、`time_parameterizer`、`chomp_constrained_planner` 等提供轨迹生成。
- **安全监测与估计**：`cbf_safety_filter`、`rta_supervisor`、`anomaly_bocpd_monitor`、`sensor_fusion_ukf_smoother`、`shape_sensing_closedloop`、`tendon_tension_allocator` 等模块用于约束投影、异常检测、传感融合与欠驱动执行器分配。
- **工作区骨架**：`pandy_dual_arm_ws` 目录提供可直接落地的双臂工作区（bringup/MoveIt/安全/场景/仿真/消息包齐全），附带 `config/`、`tools/`、`tests/` 与 CI 模板，可替换原有工作区或作为部署基线。

## 模块分组与要点
### 核心平台与支撑
- `pandy_hardware`：实现 PandY 关节与夹爪的 ros2_control System/Actuator，支持高速 CAN 或虚拟总线，负责关节状态采集与力矩下发。
- `pandy_interfaces`：集中定义控制、感知相关的自定义消息与服务，供算法包复用。
- `pandy_tools`：包含安全管理脚本、日志工具与运维辅助节点。
- `pandy_advanced`：面向原生 PandY 协议的使能、故障、阻抗与混合控制管理进程，可与 `pandy_tools` 协同。

### 单臂相关
- `pandyarm_description`：URDF/Xacro、网格与 TF 定义，支持网格/碰撞替换开关。
- `pandyarm_bringup`：组合 ros2_control、控制器 spawner 及可选安全节点的启动文件，支持 `backend=pandy|canopen` 切换。
- `pandyarm_moveit_config`：MoveIt 规划场景、SRDF、运动规划参数。
- `pandyarm_vision`：相机与标定管线的启动脚本与配置。
- `pandyarm_ee_canopen`：末端执行器 CANopen 网桥，挂接控制与状态接口。

### 双臂协作
- `pandy_dual_arm_msgs`：`DualArmMove.action` 等接口定义。
- `pandy_dual_arm_bringup`：左右臂命名空间隔离、复用用户单臂 launch 并一次性启动 MoveIt、编排器与安全节点 (`dual_arm_all_in_one.launch.py`)。
- `pandy_dual_arm_orchestrator`：汇聚左右臂 `FollowJointTrajectory`，自适应全局速度限速（含安全缩放）、延时对齐、执行超时回滚并持续发布进度 feedback。
- `pandy_dual_arm_safety`：`zone_guard` 发布速度缩放、`ft_guard` 监测力矩超限并停机。
- `pandy_dual_arm_scenarios`：基于 YAML 的任务脚本，演示交接、共搬、twist 等动作流程。
- `pandy_dual_arm_moveit`：`srdf_gen` 根据参数 YAML 生成双臂 SRDF，`aggregator.launch.py` 自动拼装 MoveIt 与双臂命名空间。
- `pandy_dual_arm_sim`：Ignition Gazebo 启动桩，留有 robot_description 与控制器的替换接口。
- `pandy_dual_arm_ws/config`：双臂限速与命名模板；`pandy_dual_arm_ws/tools/bag_record.sh` 一键录包；`pandy_dual_arm_ws/tests/` 提供冒烟测试入口。

### 控制、规划与学习
- 扭矩/阻抗控制：`adaptive_mrac_controller`、`admittance_controller`、`backstepping_controller`、`cartesian_impedance_admittance`、`phri_impedance_controller`、`hybrid_pos_force_controller`、`variable_compliance_controller`、`wbc_qp_controller`、`tsid_controller`、`osc_controller` 等。
- 优化与 MPC：`nmpc_cbf_controller`、`nmpc_tube_mpc_controller`、`sampling_mppi_controller`、`ilqr_ddp_controller`、`economic_mpc_controller`、`cosserat_mpc_controller`、`spirgrip_controller`。
- 安全滤波与监督：`cbf_safety_filter`、`rta_supervisor`、`robust_dob_loopshaping_controller`、`anomaly_bocpd_monitor`。
- 规划与时间参数化：`chomp_constrained_planner`、`jerk_scurve_planner`、`time_parameterizer`、`time_opt_bangbang_planner`、`moveit_speed_scaling_planner`、`online_velocity_scaler`。
- 学习与估计：`gp_residual_compensator`、`koopman_learner`、`ilc_repetitive_controller`、`sensor_fusion_ukf_smoother`、`shape_sensing_closedloop`、`tendon_tension_allocator`。
- 每个包均附带 README，介绍其话题接口、控制律与依赖。

## 快速开始
1. 准备 ROS 2 Humble 或 Jazzy 环境，安装 `ros2_control`、`ros2_controllers`、`moveit2` 等常用组件。
2. 将本仓库作为工作区根目录（已包含 `src/`），或把 `src/` 下各包复制到现有 `colcon` 工作区。
3. 在工作区根执行 `rosdep install --from-paths src -y --ignore-src` 以解析系统依赖；部分优化/学习包需要额外第三方库（CasADi、OSQP 等），按各自 README 安装。
4. 编译：`colcon build --symlink-install`，完成后 `source install/setup.bash`（或 `setup.zsh`）。
5. 单臂验证：`ros2 launch pandyarm_bringup bringup_combined.launch.py backend:=pandy`（可改为 `canopen` 并指定 `can_interface`）。
6. 双臂一键启动：`ros2 launch pandy_dual_arm_bringup dual_arm_all_in_one.launch.py left_params:=/path/left.yaml right_params:=/path/right.yaml moveit_params:=$(ros2 pkg prefix pandy_dual_arm_moveit)/share/pandy_dual_arm_moveit/config/both_arms_params.yaml safety_config:=$(ros2 pkg prefix pandy_dual_arm_safety)/share/pandy_dual_arm_safety/config/safety.yaml scenario:=handover scenario_config:=$(ros2 pkg prefix pandy_dual_arm_scenarios)/share/pandy_dual_arm_scenarios/config/handover.yaml`。
7. 任务执行：`ros2 action send_goal /dual_arm/move pandy_dual_arm_msgs/action/DualArmMove "{left: ..., right: ..., wait: true}"` 或运行 `ros2 run pandy_dual_arm_orchestrator dual_arm_demo`。

## 典型运行流程
- 为每条机械臂准备独立的控制器参数与硬件配置，使用命名空间 `arm_left`、`arm_right` 启动 `controller_manager` 与 `arm_controller`。
- 运行 `pandy_dual_arm_orchestrator` 后，所有轨迹命令通过 `DualArmMove.action` 分发到左右臂的 `FollowJointTrajectory`，并可在 `feedback` 中获取进度。
- 可选地启用 `pandy_dual_arm_safety`，结合 `config/both_arms_params.yaml` 实现末端距离调速与力传感器紧急停机；`zone_guard` 输出的速度缩放由 orchestrator 自动套用。
- 根据需要追加高级控制器或规划节点，模式为订阅 `/joint_states`、`~joint_target` 或 `~target_pose`，输出 `std_msgs/Float64MultiArray` 扭矩，经 `pandy_hardware` 映射到实际执行器。

## 配置与扩展
- 修改 `pandy_dual_arm_moveit/config/both_arms_params.yaml` 以对齐真实关节名、末端连杆与禁碰组合；`pandy_dual_arm_ws/config/dual_arm_limits.yaml` 用于设定左右臂的速度/加速度上限。
- `pandy_dual_arm_scenarios/config` 内的 YAML 描述左右臂轨迹，可复制扩展自定义动作。
- 需要替换单臂 bringup 时，可通过 `dual_arm_all_in_one.launch.py` 的 `user_bringup_pkg` 与 `user_bringup_file` 传入自定义启动文件；MoveIt SRDF 由 `ros2 run pandy_dual_arm_moveit srdf_gen` 根据 YAML 动态生成。
- 大多数控制包暴露 `~estop`、`~hold_current` 等服务或参数，便于与安全层联动。
- `pandy_dual_arm_ws` 用于发布精简版工作区，可按需复制或裁剪所需包。

## 注意事项
- 上机前务必校核关节索引、坐标系方向与动力学参数，错误配置会导致控制算法输出异常力矩。
- `pandy_dual_arm_safety` 默认阈值偏保守，真实使用前应结合实际夹具重量与场景验证并调整。
- 多数高阶控制器假设有精确的模型与力矩控制通路，请确保 `pandy_hardware` 与驱动器处于扭矩模式并正确采样传感数据。
- 某些优化/学习包依赖外部求解器或 GPU 加速，缺失依赖会在编译阶段暴露；可通过 `colcon build --packages-select <pkg>` 单独测试。
- 仓库可能与其他仓库共享 URDF/配置文件，若出现缺失，请根据 README 指南补齐或替换为现实版本。

## 进一步阅读
- 各控制/规划包的 README（位于 `src/<pkg>/README*.md`）提供详细接口、数学模型与调参建议。
- `pandy_dual_arm_ws/README.md` 详细列出完善版双臂工作区的包结构与配置范式，可作为部署参考。
- 若需新增控制器，遵循现有包结构：提供 `package.xml`、可执行节点、清晰的话题接口，并更新本 README 的模块分组说明。
