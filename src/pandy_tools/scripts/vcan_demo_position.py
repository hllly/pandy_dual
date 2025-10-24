#!/usr/bin/env python3
# 作者: pj（联系: 1757853547@qq.com）
import rclpy, math
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration
class Demo(Node):
    def __init__(self):
        super().__init__('pandy_vcan_demo')
        self.pub = self.create_publisher(JointTrajectory, '/arm_controller/joint_trajectory', 10)
        self.timer = self.create_timer(2.0, self.tick)
        self.joints = ['j1','j2','j3','j4','j5','j6']
        self.phase = 0
    def tick(self):
        msg = JointTrajectory()
        msg.joint_names = self.joints
        p = JointTrajectoryPoint()
        self.phase += 1
        tgt = 0.2*math.sin(self.phase*0.5)
        p.positions = [tgt, 0.0, 0.0, 0.0, 0.0, 0.0]
        p.time_from_start = Duration(sec=1, nanosec=0)
        msg.points = [p]
        self.pub.publish(msg)
        self.get_logger().info(f"Sent target j1={tgt:.3f} rad")
def main():
    rclpy.init(); rclpy.spin(Demo()); rclpy.shutdown()
if __name__=='__main__':
    main()
