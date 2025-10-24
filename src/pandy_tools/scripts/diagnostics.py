#!/usr/bin/env python3
# 作者: pj（联系: 1757853547@qq.com）
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from pandy_interfaces.srv import ParamRead
class Diag(Node):
    def __init__(self):
        super().__init__('pandy_diagnostics')
        self.cli = self.create_client(ParamRead, '/pandy_system/param_read')
        self.pub = self.create_publisher(JointState, 'pandy/raw_state', 10)
        self.create_timer(0.05, self.tick)  # 定时频率约 20 Hz
    def tick(self):
        if not self.cli.service_is_ready(): return
        js = JointState(); js.name=[f'j{i}' for i in range(1,7)]
        # 通过参数隧道读取角度/速度/力矩作为兜底方案
        for nid in range(1,7):
            # 读取角度
            req = ParamRead.Request(); req.node_id=nid; req.address=38001; req.data_type=0
            fut = self.cli.call_async(req); rclpy.spin_until_future_complete(self, fut, timeout_sec=0.05)
            js.position.append(float(getattr(fut.result(), 'f32', 0.0)) * 3.1415926/180.0 if fut.result() and fut.result().ok else 0.0)
        self.pub.publish(js)
def main():
    rclpy.init(); rclpy.spin(Diag()); rclpy.shutdown()
if __name__ == '__main__':
    main()
