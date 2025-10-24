import rclpy
from rclpy.node import Node
from geometry_msgs.msg import WrenchStamped
from controller_manager_msgs.srv import SwitchController

class FTGuard(Node):
    def __init__(self):
        super().__init__('ft_guard')
        self.declare_parameter('ft_topic_left', '/arm_left/ft_sensor/wrench')
        self.declare_parameter('ft_topic_right', '/arm_right/ft_sensor/wrench')
        self.declare_parameter('force_threshold_n', 80.0)
        self.declare_parameter('torque_threshold_nm', 5.0)
        self.declare_parameter('controller_manager_left', '/arm_left/controller_manager/switch_controller')
        self.declare_parameter('controller_manager_right', '/arm_right/controller_manager/switch_controller')
        self.declare_parameter('controllers_to_stop', ['arm_controller'])
        self.declare_parameter('strictness', 2)

        self.create_subscription(WrenchStamped, self.get_parameter('ft_topic_left').value, self._on_wrench, 10)
        self.create_subscription(WrenchStamped, self.get_parameter('ft_topic_right').value, self._on_wrench, 10)
        self.left_cm = self.create_client(SwitchController, self.get_parameter('controller_manager_left').value)
        self.right_cm = self.create_client(SwitchController, self.get_parameter('controller_manager_right').value)

    def _over(self, w: WrenchStamped):
        f = w.wrench.force; t = w.wrench.torque
        fn = (f.x*f.x+f.y*f.y+f.z*f.z) ** 0.5
        tn = (t.x*t.x+t.y*t.y+t.z*t.z) ** 0.5
        return (fn > float(self.get_parameter('force_threshold_n').value)) or (tn > float(self.get_parameter('torque_threshold_nm').value))

    def _on_wrench(self, msg):
        if self._over(msg):
            self.get_logger().warn('FT threshold exceeded, stopping controllers!')
            self.stop_both()

    def stop_both(self):
        req = SwitchController.Request()
        req.stop_controllers = list(self.get_parameter('controllers_to_stop').value)
        req.strictness = int(self.get_parameter('strictness').value)
        for cm in (self.left_cm, self.right_cm):
            if not cm.service_is_ready():
                cm.wait_for_service(timeout_sec=0.5)
        for cm in (self.left_cm, self.right_cm):
            try:
                fut = cm.call_async(req)
                rclpy.spin_until_future_complete(self, fut, timeout_sec=1.0)
            except Exception as e:
                self.get_logger().error(f'SwitchController call failed: {e}')

def main():
    rclpy.init(); node = FTGuard()
    try: rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
