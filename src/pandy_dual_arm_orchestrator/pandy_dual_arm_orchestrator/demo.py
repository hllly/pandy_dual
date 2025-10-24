import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from pandy_dual_arm_msgs.action import DualArmMove
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
import math

class Demo(Node):
    def __init__(self):
        super().__init__('dual_arm_demo')
        self.client = ActionClient(self, DualArmMove, 'dual_arm/move')

    def make_traj(self, joint_names, phase=0.0):
        traj = JointTrajectory()
        traj.joint_names = joint_names
        # 简单的三点正弦式轨迹
        for i, t in enumerate([0.0, 2.0, 4.0]):
            p = JointTrajectoryPoint()
            p.positions = [0.25*math.sin(phase + k*0.1 + t*0.5) for k in range(len(joint_names))]
            p.velocities = [0.0]*len(joint_names)
            p.accelerations = [0.0]*len(joint_names)
            p.time_from_start.sec = int(t)
            p.time_from_start.nanosec = int((t - int(t))*1e9)
            traj.points.append(p)
        return traj

def main():
    rclpy.init()
    node = Demo()
    if not node.client.wait_for_server(timeout_sec=5.0):
        node.get_logger().error("dual_arm/move action server not available")
        rclpy.shutdown()
        return
    left = node.make_traj(['left_joint_1','left_joint_2','left_joint_3','left_joint_4','left_joint_5','left_joint_6'], phase=0.0)
    right = node.make_traj(['right_joint_1','right_joint_2','right_joint_3','right_joint_4','right_joint_5','right_joint_6'], phase=1.0)
    goal = DualArmMove.Goal()
    goal.left = left
    goal.right = right
    goal.wait = True

    future = node.client.send_goal_async(goal)
    rclpy.spin_until_future_complete(node, future)
    goal_handle = future.result()
    if not goal_handle.accepted:
        node.get_logger().error("Goal rejected")
        rclpy.shutdown()
        return
    res_future = goal_handle.get_result_async()
    rclpy.spin_until_future_complete(node, res_future)
    res = res_future.result().result
    node.get_logger().info(f"Result: success={res.success}, message={res.message}")
    rclpy.shutdown()
