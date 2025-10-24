#!/usr/bin/env python3
# 作者: pj（联系: 1757853547@qq.com）
import rclpy, math
from rclpy.node import Node
from std_msgs.msg import Float64
from std_msgs.msg import Float64MultiArray
from pandy_interfaces.srv import SetVelocity
class VelNode(Node):
    def __init__(self):
        super().__init__('pandy_velocity_cmd')
        self.cli = self.create_client(SetVelocity, '/pandy_system/set_velocity')
        self.sub = self.create_subscription(Float64MultiArray, 'pandy/velocity', self.on_vels, 10)
        self.get_logger().info('Publish Float64MultiArray (rad/s) to topic "pandy/velocity" in joint order j1..j6')
    def on_vels(self, msg:Float64MultiArray):
        if not self.cli.service_is_ready(): return
        for idx, v in enumerate(msg.data):
            req = SetVelocity.Request(); req.node_id = idx+1; req.velocity_rads = float(v)
            fut = self.cli.call_async(req)
            rclpy.spin_until_future_complete(self, fut, timeout_sec=0.2)
def main():
    rclpy.init(); rclpy.spin(VelNode()); rclpy.shutdown()
if __name__ == '__main__':
    main()
