import rclpy, math
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Float32

class ZoneGuard(Node):
    def __init__(self):
        super().__init__('zone_guard')
        self.declare_parameter('min_ee_distance_m', 0.25)
        self.declare_parameter('slowdown_distance_m', 0.40)
        self.declare_parameter('left_ee_topic', '/arm_left/ee_pose')
        self.declare_parameter('right_ee_topic', '/arm_right/ee_pose')
        self.declare_parameter('scale_min', 0.2)
        self.left = None; self.right = None
        self.create_subscription(PoseStamped, self.get_parameter('left_ee_topic').value, self._on_left, 10)
        self.create_subscription(PoseStamped, self.get_parameter('right_ee_topic').value, self._on_right, 10)
        self.pub = self.create_publisher(Float32, '/dual_arm/safety/velocity_scale', 1)
        self.create_timer(0.05, self.tick)
    def _on_left(self, msg): self.left = msg
    def _on_right(self, msg): self.right = msg
    def tick(self):
        scale = 1.0
        if self.left and self.right:
            dx = self.left.pose.position.x - self.right.pose.position.x
            dy = self.left.pose.position.y - self.right.pose.position.y
            dz = self.left.pose.position.z - self.right.pose.position.z
            d = math.sqrt(dx*dx+dy*dy+dz*dz)
            dmin = float(self.get_parameter('min_ee_distance_m').value)
            dslow = float(self.get_parameter('slowdown_distance_m').value)
            smin = float(self.get_parameter('scale_min').value)
            if d < dmin: scale = smin
            elif d < dslow:
                t = (d - dmin)/max(1e-6,(dslow-dmin))
                scale = smin + (1.0 - smin)*max(0.0, min(1.0, t))
        self.pub.publish(Float32(data=float(scale)))

def main():
    rclpy.init(); n=ZoneGuard()
    try: rclpy.spin(n)
    finally: n.destroy_node(); rclpy.shutdown()
