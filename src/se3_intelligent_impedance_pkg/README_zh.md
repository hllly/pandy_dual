# se3_intelligent_impedance

- 智能阻抗算法

将本目录放入 `ros2_ws/src/`，编译：
```bash
colcon build --packages-select se3_intelligent_impedance
source install/setup.bash
```

- 修改 `include/robot_kin/robot_kin.hpp` 接入你的 FK/Jacobian。
- 修改 `src/se3_int_impedance_controller.cpp` 里的关节名与硬件一致。
- 通过 `launch/se3_int_impedance.launch.py` 配合你的 ros2_control 硬件启动。
