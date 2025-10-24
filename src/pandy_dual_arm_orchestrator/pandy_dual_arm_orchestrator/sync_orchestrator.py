import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer, ActionClient, CancelResponse
from builtin_interfaces.msg import Duration as DurationMsg
from std_msgs.msg import Float32
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from pandy_dual_arm_msgs.action import DualArmMove
import time

def _stretch_for_velocity(traj: JointTrajectory, max_vel: float) -> JointTrajectory:
    if not traj.points:
        return traj
    out = JointTrajectory()
    out.joint_names = list(traj.joint_names)
    last = None
    t_accum = 0.0
    for pt in traj.points:
        if last is None:
            dt = max(1e-3, pt.time_from_start.sec + pt.time_from_start.nanosec*1e-9)
        else:
            dt = max(1e-3, (pt.time_from_start.sec + pt.time_from_start.nanosec*1e-9) - last[1])
        if last is None:
            scale = 1.0
        else:
            diffs = [abs(a-b) for a,b in zip(pt.positions, last[0])]
            req_dt = max([d/max_vel if max_vel>1e-9 else dt for d in diffs] + [dt])
            scale = req_dt / dt
        t_accum += dt*scale
        npt = JointTrajectoryPoint()
        npt.positions = list(pt.positions)
        npt.velocities = list(pt.velocities) if pt.velocities else [0.0]*len(out.joint_names)
        npt.accelerations = list(pt.accelerations) if pt.accelerations else [0.0]*len(out.joint_names)
        npt.time_from_start.sec = int(t_accum)
        npt.time_from_start.nanosec = int((t_accum-int(t_accum))*1e9)
        out.points.append(npt)
        last = (pt.positions, pt.time_from_start.sec + pt.time_from_start.nanosec*1e-9)
    return out

def _shift_time(traj: JointTrajectory, dt: float) -> JointTrajectory:
    out = JointTrajectory(); out.joint_names = list(traj.joint_names)
    for pt in traj.points:
        t = pt.time_from_start.sec + pt.time_from_start.nanosec*1e-9 + dt
        npt = JointTrajectoryPoint()
        npt.positions = list(pt.positions)
        npt.velocities = list(pt.velocities) if pt.velocities else [0.0]*len(out.joint_names)
        npt.accelerations = list(pt.accelerations) if pt.accelerations else [0.0]*len(out.joint_names)
        npt.time_from_start.sec = int(t); npt.time_from_start.nanosec = int((t-int(t))*1e9)
        out.points.append(npt)
    return out

def _scale_time(traj: JointTrajectory, scale: float) -> JointTrajectory:
    out = JointTrajectory(); out.joint_names = list(traj.joint_names)
    for pt in traj.points:
        t = (pt.time_from_start.sec + pt.time_from_start.nanosec*1e-9) / max(1e-6, scale)
        npt = JointTrajectoryPoint()
        npt.positions = list(pt.positions)
        npt.velocities = list(pt.velocities) if pt.velocities else [0.0]*len(out.joint_names)
        npt.accelerations = list(pt.accelerations) if pt.accelerations else [0.0]*len(out.joint_names)
        npt.time_from_start.sec = int(t); npt.time_from_start.nanosec = int((t-int(t))*1e9)
        out.points.append(npt)
    return out

class DualArmOrchestrator(Node):
    def __init__(self):
        super().__init__('dual_arm_orchestrator')
        self.declare_parameter('left_ns', 'arm_left')
        self.declare_parameter('right_ns', 'arm_right')
        self.declare_parameter('timeout_sec', 60.0)
        self.declare_parameter('time_align_mode', 'delay')
        self.declare_parameter('time_align_delay_sec', 0.02)
        self.declare_parameter('max_joint_velocity', 1.0)
        self.declare_parameter('enable_velocity_scale_topic', True)

        left_ns = self.get_parameter('left_ns').get_parameter_value().string_value
        right_ns = self.get_parameter('right_ns').get_parameter_value().string_value

        self.left_client = ActionClient(self, FollowJointTrajectory,
            f'/{left_ns}/joint_trajectory_controller/follow_joint_trajectory')
        self.right_client = ActionClient(self, FollowJointTrajectory,
            f'/{right_ns}/joint_trajectory_controller/follow_joint_trajectory')

        self.server = ActionServer(self, DualArmMove, 'dual_arm/move',
            execute_callback=self.execute_cb, goal_callback=self.goal_cb, cancel_callback=self.cancel_cb)

        self.vel_scale = 1.0
        if self.get_parameter('enable_velocity_scale_topic').value:
            self.create_subscription(Float32, '/dual_arm/safety/velocity_scale', self._on_scale, 1)

        self.get_logger().info(f'[DualArmOrchestrator] Left={left_ns}, Right={right_ns}')

    def _on_scale(self, msg: Float32):
        try: self.vel_scale = float(max(0.05, min(1.0, msg.data)))
        except Exception: self.vel_scale = 1.0

    def goal_cb(self, goal_request):
        return rclpy.action.GoalResponse.ACCEPT

    def cancel_cb(self, goal_handle):
        return CancelResponse.ACCEPT

    async def execute_cb(self, goal_handle):
        goal = goal_handle.request; wait = goal.wait
        if not self.left_client.wait_for_server(timeout_sec=5.0):
            goal_handle.abort(); return DualArmMove.Result(success=False, message='Left action unavailable')
        if not self.right_client.wait_for_server(timeout_sec=5.0):
            goal_handle.abort(); return DualArmMove.Result(success=False, message='Right action unavailable')

        timeout_sec = float(self.get_parameter('timeout_sec').value)
        mode = self.get_parameter('time_align_mode').get_parameter_value().string_value
        delay = float(self.get_parameter('time_align_delay_sec').value)
        max_vel = float(self.get_parameter('max_joint_velocity').value)

        left = _stretch_for_velocity(goal.left, max_vel)
        right = _stretch_for_velocity(goal.right, max_vel)
        if self.vel_scale < 0.999:
            left = _scale_time(left, self.vel_scale); right = _scale_time(right, self.vel_scale)
        if mode == 'delay':
            left = _shift_time(left, delay); right = _shift_time(right, delay)

        L = FollowJointTrajectory.Goal(); L.trajectory = left
        R = FollowJointTrajectory.Goal(); R.trajectory = right

        lf = self.left_client.send_goal_async(L); rf = self.right_client.send_goal_async(R)
        LGH = await lf; RGH = await rf
        if not LGH.accepted or not RGH.accepted:
            if LGH.accepted: await LGH.cancel_goal_async()
            if RGH.accepted: await RGH.cancel_goal_async()
            goal_handle.abort(); return DualArmMove.Result(success=False, message='Goal rejected')

        if not wait:
            goal_handle.succeed(); return DualArmMove.Result(success=True, message='Dispatched')

        lres = LGH.get_result_async(); rres = RGH.get_result_async()
        start = time.time()
        def tot(tr): 
            return max([p.time_from_start.sec + p.time_from_start.nanosec*1e-9 for p in tr.points] + [1.0])
        lT = tot(left); rT = tot(right)

        while True:
            dl = lres.done(); dr = rres.done()
            el = time.time()-start
            fb = DualArmMove.Feedback()
            fb.elapsed = DurationMsg(sec=int(el), nanosec=int((el-int(el))*1e9))
            fb.progress_left = float(min(1.0, el/max(1e-3,lT)))
            fb.progress_right = float(min(1.0, el/max(1e-3,rT)))
            goal_handle.publish_feedback(fb)
            if dl and dr: break
            if el > timeout_sec:
                if not dl: await LGH.cancel_goal_async()
                if not dr: await RGH.cancel_goal_async()
                goal_handle.abort(); return DualArmMove.Result(success=False, message=f'Timeout {timeout_sec}s')
            await rclpy.task.Future().asyncio_loop.run_in_executor(None, time.sleep, 0.05)

        LR = await lres; RR = await rres
        ok = (LR.status == 0 and RR.status == 0)
        if ok: goal_handle.succeed()
        else: goal_handle.abort()
        return DualArmMove.Result(success=bool(ok), message=f'Left={LR.status}, Right={RR.status}')

def main():
    rclpy.init(); node = DualArmOrchestrator()
    try: rclpy.spin(node)
    finally:
        node.destroy_node(); rclpy.shutdown()
