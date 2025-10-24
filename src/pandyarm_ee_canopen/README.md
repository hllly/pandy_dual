# pandyarm_ee_canopen
ISO 9409-1-50 末端（夹爪等）通过 CANopen (CiA‑402) 接入，桥接 ROS 2 `control_msgs/GripperCommand` 动作。
## 使用
```bash
colcon build --symlink-install
source install/setup.bash
# 离线（vcan0）
sudo modprobe vcan && sudo ip link add dev vcan0 type vcan && sudo ip link set up vcan0
ros2 launch pandyarm_ee_canopen ee_canopen_vcan.launch.py
# 真机（can0）
ros2 launch pandyarm_ee_canopen ee_canopen_can.launch.py can_interface:=can0 node_id:=7
# 下发动作（例如张开 50mm）
ros2 action send_goal /gripper_cmd control_msgs/action/GripperCommand "{command: {position: 0.050, max_effort: 0.0}}"
```
## 参数
见 `config/gripper_defaults.yaml`。注意把 `counts_per_meter` 根据执行器标定。
## 说明
- 实现了 NMT 启动、CiA‑402 使能、Profile Position 目标位移、到位判定（Statusword bit10）。
- 仅支持 **expedited SDO**（<=4 字节）；高性能建议结合 PDO/ros2_canopen。
- ISO 9409-1-50 可视化宏在 `urdf/iso_9409_1_50_adapter.xacro`。
