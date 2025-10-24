#!/usr/bin/env python3
# 作者: pj（联系: 1757853547@qq.com）
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
from pandy_interfaces.srv import SetTorque
class TorNode(Node):
    def __init__(self):
        super().__init__('pandy_torque_cmd')
        self.cli = self.create_client(SetTorque, '/pandy_system/set_torque')
        self.sub = self.create_subscription(Float64MultiArray, 'pandy/torque', self.on_tor, 10)
        self.get_logger().info('Publish Float64MultiArray (Nm) to topic "pandy/torque" in joint order j1..j6')
    def on_tor(self, msg:Float64MultiArray):
        if not self.cli.service_is_ready(): return
        for idx, t in enumerate(msg.data):
            req = SetTorque.Request(); req.node_id = idx+1; req.torque_nm = float(t)
            fut = self.cli.call_async(req)
            rclpy.spin_until_future_complete(self, fut, timeout_sec=0.2)
def main():
    rclpy.init(); rclpy.spin(TorNode()); rclpy.shutdown()
if __name__ == '__main__':
    main()
