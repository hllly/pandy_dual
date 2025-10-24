import rclpy, yaml, os
from rclpy.node import Node
from rclpy.action import ActionClient
from pandy_dual_arm_msgs.action import DualArmMove
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

def _traj(names, pts):
    tr = JointTrajectory(); tr.joint_names = list(names)
    for e in pts:
        p = JointTrajectoryPoint()
        p.positions = list(e.get('positions',[0.0]*len(names)))
        p.velocities = list(e.get('velocities',[0.0]*len(names)))
        p.accelerations = list(e.get('accelerations',[0.0]*len(names)))
        t = float(e.get('t',1.0))
        p.time_from_start.sec = int(t); p.time_from_start.nanosec = int((t-int(t))*1e9)
        tr.points.append(p)
    return tr

class Scenario(Node):
    def __init__(self, nodename, default_cfg):
        super().__init__(nodename)
        self.declare_parameter('config', default_cfg)
        cfg = self.get_parameter('config').get_parameter_value().string_value or default_cfg
        with open(os.path.expanduser(cfg),'r') as f:
            self.cfg = yaml.safe_load(f)
        self.cli = ActionClient(self, DualArmMove, 'dual_arm/move')
        if not self.cli.wait_for_server(timeout_sec=5.0):
            self.get_logger().error('dual_arm/move not available'); return
        goal = DualArmMove.Goal()
        goal.left = _traj(self.cfg['left']['joint_names'], self.cfg['left']['points'])
        goal.right = _traj(self.cfg['right']['joint_names'], self.cfg['right']['points'])
        goal.wait = True
        fut = self.cli.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, fut)
        gh = fut.result()
        if gh and gh.accepted:
            rf = gh.get_result_async()
            rclpy.spin_until_future_complete(self, rf)
            res = rf.result().result
            self.get_logger().info(f'scenario done: success={res.success}, msg={res.message}')
        else:
            self.get_logger().error('goal rejected')
