#!/usr/bin/env python3
import rclpy, math, time
from rclpy.node import Node
from std_srvs.srv import Trigger
from geometry_msgs.msg import PoseStamped
import tf2_ros, tf_transformations as tft

class TagToPosePlanner(Node):
    def __init__(self):
        super().__init__('tag_to_pose_planner')
        self.cfg = {
            'tag_frame': self.declare_parameter('tag_frame', 'tag_0').value,
            'base_frame': self.declare_parameter('base_frame', 'base_link').value,
            'tcp_frame': self.declare_parameter('tcp_frame', 'tool0').value,
            'approach_m': float(self.declare_parameter('approach_m', 0.10).value),
            'retreat_m': float(self.declare_parameter('retreat_m', 0.10).value),
            'yaw_deg': float(self.declare_parameter('yaw_deg', 0.0).value),
            'pitch_deg': float(self.declare_parameter('pitch_deg', 180.0).value),
            'roll_deg': float(self.declare_parameter('roll_deg', 0.0).value),
            'vel': float(self.declare_parameter('velocity_scaling', 0.3).value),
            'acc': float(self.declare_parameter('accel_scaling', 0.3).value),
        }
        self.buffer = tf2_ros.Buffer(cache_time=rclpy.duration.Duration(seconds=5.0))
        self.listener = tf2_ros.TransformListener(self.buffer, self)
        self.srv = self.create_service(Trigger, 'plan_to_tag_and_execute', self.on_trigger)

        # 延迟导入 MoveIt commander，避免未安装 MoveIt 时崩溃
        try:
            import moveit_commander
            moveit_commander.roscpp_initialize([])
            self.moveit = moveit_commander.MoveGroupCommander('manipulator')
            self.moveit.set_end_effector_link(self.cfg['tcp_frame'])
            self.moveit.set_max_velocity_scaling_factor(self.cfg['vel'])
            self.moveit.set_max_acceleration_scaling_factor(self.cfg['acc'])
            self.get_logger().info('MoveIt commander initialized.')
        except Exception as e:
            self.get_logger().error(f'MoveIt commander init failed: {e}')
            self.moveit = None

    def lookup(self, target_frame, timeout=1.0):
        try:
            t = self.buffer.lookup_transform(self.cfg['base_frame'], target_frame, rclpy.time.Time(), rclpy.duration.Duration(seconds=timeout))
            return t
        except Exception as e:
            self.get_logger().warn(f'No TF {self.cfg["base_frame"]} -> {target_frame}: {e}')
            return None

    def on_trigger(self, req, resp):
        if self.moveit is None:
            resp.success = False; resp.message = 'MoveIt not available'; return resp
        tag_tf = self.lookup(self.cfg['tag_frame'], 2.0)
        if tag_tf is None:
            resp.success = False; resp.message = 'Tag TF not found'; return resp

        # 在基座坐标系构造靠近姿态：
        # 1) 标签在基座下的姿态
        tx,ty,tz = tag_tf.transform.translation.x, tag_tf.transform.translation.y, tag_tf.transform.translation.z
        q = tag_tf.transform.rotation
        q_tag = [q.x,q.y,q.z,q.w]

        # 2) 额外旋转，使 TCP -Z 对齐标签 +Z（默认绕标签 X 轴 180°）
        q_extra = tft.quaternion_from_euler(
            math.radians(self.cfg['roll_deg']),
            math.radians(self.cfg['pitch_deg']),
            math.radians(self.cfg['yaw_deg'])
        )
        q_goal = tft.quaternion_multiply(q_tag, q_extra)

        # 3) 沿标签 +Z 的靠近偏移：R_tag * [0,0,+approach]
        R_tag = tft.quaternion_matrix(q_tag)[:3,:3]
        off = R_tag.dot([0.0, 0.0, float(self.cfg['approach_m'])])
        ax,ay,az = tx+off[0], ty+off[1], tz+off[2]

        pose = PoseStamped()
        pose.header.frame_id = self.cfg['base_frame']
        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = ax, ay, az
        pose.pose.orientation.x, pose.pose.orientation.y, pose.pose.orientation.z, pose.pose.orientation.w = q_goal

        # 规划并执行
        self.moveit.set_pose_target(pose, self.cfg['tcp_frame'])
        plan = self.moveit.plan()
        ok = False
        try:
            ok = self.moveit.execute(plan[1], wait=True) if isinstance(plan, tuple) else self.moveit.execute(plan, wait=True)
        except Exception as e:
            self.get_logger().error(f'Execute failed: {e}')
            ok = False

        # 可选：按 retreat_m 沿原轨迹后撤（第二段简单规划）
        if ok and self.cfg['retreat_m']>0.0:
            off2 = R_tag.dot([0.0, 0.0, float(self.cfg['retreat_m'])])
            pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = ax+off2[0], ay+off2[1], az+off2[2]
            self.moveit.set_pose_target(pose, self.cfg['tcp_frame'])
            try:
                plan2 = self.moveit.plan()
                ok = ok and (self.moveit.execute(plan2[1], wait=True) if isinstance(plan2, tuple) else self.moveit.execute(plan2, wait=True))
            except Exception as e:
                self.get_logger().error(f'Retreat execute failed: {e}')
                ok = False

        resp.success = bool(ok)
        resp.message = 'Done' if ok else 'Failed'
        return resp

def main():
    rclpy.init()
    rclpy.spin(TagToPosePlanner())
    rclpy.shutdown()

if __name__=='__main__':
    main()
