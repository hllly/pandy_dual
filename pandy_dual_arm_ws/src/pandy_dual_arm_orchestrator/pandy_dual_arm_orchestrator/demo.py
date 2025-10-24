import rclpy, math
from rclpy.node import Node
from rclpy.action import ActionClient
from pandy_dual_arm_msgs.action import DualArmMove
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

class Demo(Node):
    def __init__(self):
        super().__init__('dual_arm_demo')
        self.cli = ActionClient(self, DualArmMove, 'dual_arm/move')

    def make(self, names, phase=0.0):
        tr = JointTrajectory(); tr.joint_names = names
        for t in [0.0, 2.0, 4.0]:
            p = JointTrajectoryPoint()
            p.positions = [0.25*math.sin(phase + i*0.1 + t*0.5) for i in range(len(names))]
            p.velocities = [0.0]*len(names); p.accelerations = [0.0]*len(names)
            p.time_from_start.sec = int(t); p.time_from_start.nanosec = int((t-int(t))*1e9)
            tr.points.append(p)
        return tr

def main():
    rclpy.init(); n = Demo()
    if not n.cli.wait_for_server(timeout_sec=5.0):
        n.get_logger().error('dual_arm/move not available'); rclpy.shutdown(); return
    left = n.make(['left_joint_1','left_joint_2','left_joint_3','left_joint_4','left_joint_5','left_joint_6'], 0.0)
    right = n.make(['right_joint_1','right_joint_2','right_joint_3','right_joint_4','right_joint_5','right_joint_6'], 1.0)
    goal = DualArmMove.Goal(); goal.left = left; goal.right = right; goal.wait = True
    f = n.cli.send_goal_async(goal); rclpy.spin_until_future_complete(n, f)
    gh = f.result(); resf = gh.get_result_async(); rclpy.spin_until_future_complete(n, resf)
    res = resf.result().result; n.get_logger().info(f'Result: {res.success} {res.message}'); rclpy.shutdown()
