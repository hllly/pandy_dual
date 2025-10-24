# se3_intelligent_impedance

**可编译 C/C++ 版（ROS 2）智能阻抗控制器** —— 李群 SE(3) 误差 + 力感知自适应 + 能量罐被动性。

## 使用
1. 将本包放入 `ros2_ws/src/`：
2. 编译：
   ```bash
   cd ~/ros2_ws
   colcon build --packages-select se3_intelligent_impedance
   source install/setup.bash
   ```
3. 修改：
   - `include/robot_kin/robot_kin.hpp`：实现你的前向运动学与雅可比。
   - `src/se3_int_impedance_controller.cpp`：把 joint 名称改成你的硬件接口名。
4. 运行（示例 spawner，需要你自己的 ros2_control 硬件 YAML）：
   ```bash
   ros2 run controller_manager spawner se3_intelligent_impedance
   ```

## 提示
- `J、ξ、w` 必须在同一坐标系（工具或基座），不一致请用 Adjoint 变换。
- 初次调试建议关闭积分（默认即关），先空中运动再导入接触任务。
