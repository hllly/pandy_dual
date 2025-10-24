#!/usr/bin/env python3
# 作者: hll（联系: 1757853547@qq.com）
import rclpy, math, yaml, os
from rclpy.node import Node
from pandy_interfaces.msg import HybridCmd
from pandy_interfaces.srv import RawCommand
from raw_packer import build_frames

class HybridNode(Node):
    def __init__(self):
        super().__init__('pandy_hybrid_node')
        cfg_path = self.declare_parameter('protocol_map', '').value
        if not cfg_path or not os.path.exists(cfg_path):
            self.get_logger().warn('protocol_map param not set; using default under pandyarm_bringup/config')
            cfg_path = os.path.join(os.path.expanduser('~'), 'pandyarm_fullstack_advanced', 'src', 'pandyarm_bringup', 'config', 'pandy_protocol_map.yaml')
        with open(cfg_path, 'r', encoding='utf-8') as f:
            self.map = yaml.safe_load(f)
        self.dir = self.map.get('direction', [1,1,1,1,1,1])
        self.zero = self.map.get('zero_offset_deg', [0,0,0,0,0,0])
        self.cli = self.create_client(RawCommand, '/pandy_system/raw_command')
        self.sub = self.create_subscription(HybridCmd, 'pandy/hybrid_cmd', self.on_cmd, 10)
        self.get_logger().info(f'HybridNode map: {cfg_path}')

    def mech_deg(self, idx, rad):
        return ( (rad / float(self.dir[idx])) * 180.0 / math.pi ) + float(self.zero[idx])

    def on_cmd(self, msg:HybridCmd):
        if not self.cli.service_is_ready(): return
        mode_cfg = self.map['modes']['hybrid']
        for i in range(min(6, len(msg.position_rad))):
            values = {
                'angle_deg': self.mech_deg(i, msg.position_rad[i]),
                'torque_01': float(msg.torque_nm[i] if i < len(msg.torque_nm) else 0.0),
                'mode_flag': int(msg.mode_flag[i] if i < len(msg.mode_flag) else 0),
            }
            frames = build_frames(mode_cfg, values)
            for cmd_id, payload in frames:
                req = RawCommand.Request()
                req.node_id = i+1
                req.cmd_id = int(cmd_id)
                req.payload = list(payload)
                fut = self.cli.call_async(req)
                rclpy.spin_until_future_complete(self, fut, timeout_sec=0.05)

def main():
    rclpy.init()
    rclpy.spin(HybridNode())
    rclpy.shutdown()

if __name__ == '__main__':
    main()
