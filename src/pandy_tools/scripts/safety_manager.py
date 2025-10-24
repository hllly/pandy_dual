#!/usr/bin/env python3
# 作者: pj（联系: 1757853547@qq.com）
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool
from pandy_interfaces.srv import SystemOrder
ORDER_ESTOP = 0x06
class SafetyManager(Node):
    def __init__(self):
        super().__init__('pandy_safety_manager')
        self.cli = self.create_client(SystemOrder, '/pandy_system/system_order')
        self.sub = self.create_subscription(Bool, 'e_stop', self.on_estop, 10)
        self.get_logger().info('SafetyManager ready; publish Bool on /e_stop to trigger ESTOP')
    def on_estop(self, msg:Bool):
        if not self.cli.service_is_ready():
            self.get_logger().warn('SystemOrder service not ready')
            return
        req = SystemOrder.Request()
        req.node_id = 0
        req.order_num = ORDER_ESTOP
        req.order_flag = 0
        future = self.cli.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=1.0)
        ok = getattr(future.result(), 'ok', False)
        self.get_logger().warn(f'ESTOP sent, ok={ok}')
def main():
    rclpy.init(); rclpy.spin(SafetyManager()); rclpy.shutdown()
if __name__ == '__main__':
    main()
