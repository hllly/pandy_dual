#!/usr/bin/env python3
import rclpy, math
from rclpy.node import Node
from control_msgs.action import GripperCommand
from rclpy.action import ActionServer
from rclpy.executors import MultiThreadedExecutor
from canopen_sdo import CanOpenSocket
from cia402_common import enable_operation, set_mode, move_profile_position, wait_target_reached, MODE_PROFILE_POS, u32, u16, s32, IDX_PROFILE_VEL, IDX_PROFILE_ACC, IDX_PROFILE_DEC

class GripperCanOpen(Node):
    def __init__(self):
        super().__init__('gripper_canopen')
        self.declare_parameter('can_interface', 'can0')
        self.declare_parameter('node_id', 7)
        self.declare_parameter('min_width_m', 0.0)
        self.declare_parameter('max_width_m', 0.085)
        self.declare_parameter('counts_per_meter', 100000.0)
        self.declare_parameter('profile_velocity_counts_s', 15000.0)
        self.declare_parameter('profile_accel_counts_s2',  60000.0)
        self.declare_parameter('profile_decel_counts_s2',  60000.0)
        self.iface = self.get_parameter('can_interface').value
        self.nid   = int(self.get_parameter('node_id').value)
        self.min_w = float(self.get_parameter('min_width_m').value)
        self.max_w = float(self.get_parameter('max_width_m').value)
        self.cpm   = float(self.get_parameter('counts_per_meter').value)
        self.v_prof= float(self.get_parameter('profile_velocity_counts_s').value)
        self.a_prof= float(self.get_parameter('profile_accel_counts_s2').value)
        self.d_prof= float(self.get_parameter('profile_decel_counts_s2').value)
        self.sock = CanOpenSocket(self.iface, timeout=0.05)
        try:
            self.sock.nmt_command(0x01, self.nid)  # 启动
        except Exception as e:
            self.get_logger().warn(f'NMT start failed: {e}')
        set_mode(self.sock, self.nid, MODE_PROFILE_POS)
        self.sock.sdo_download_exp(self.nid, IDX_PROFILE_VEL, 0, u32(int(self.v_prof)))
        self.sock.sdo_download_exp(self.nid, IDX_PROFILE_ACC, 0, u32(int(self.a_prof)))
        self.sock.sdo_download_exp(self.nid, IDX_PROFILE_DEC, 0, u32(int(self.d_prof)))
        if not enable_operation(self.sock, self.nid):
            self.get_logger().error('Enable operation failed')
        else:
            self.get_logger().info('CiA-402 ready (Profile Position).')
        self.server = ActionServer(self, GripperCommand, 'gripper_cmd', self.execute_cb)
    def width_to_counts(self, width_m: float) -> int:
        w = max(self.min_w, min(self.max_w, width_m))
        return int(round((w - self.min_w) * self.cpm))
    async def execute_cb(self, goal_handle):
        cmd = goal_handle.request
        target_w = float(cmd.command.position)
        tgt = self.width_to_counts(target_w)
        self.get_logger().info(f'GripperCommand: width={target_w:.4f} m -> {tgt} counts')
        ok = move_profile_position(self.sock, self.nid, tgt, start_immediate=True)
        if not ok:
            goal_handle.abort()
            return GripperCommand.Result(position=target_w, effort=cmd.command.max_effort, stalled=False, reached=False)
        reached = wait_target_reached(self.sock, self.nid, timeout=5.0)
        if reached:
            goal_handle.succeed()
            return GripperCommand.Result(position=target_w, effort=cmd.command.max_effort, stalled=False, reached=True)
        else:
            goal_handle.abort()
            return GripperCommand.Result(position=target_w, effort=cmd.command.max_effort, stalled=True, reached=False)
def main():
    rclpy.init()
    node = GripperCanOpen()
    exec = MultiThreadedExecutor()
    exec.add_node(node)
    try:
        exec.spin()
    finally:
        exec.shutdown()
        node.destroy_node()
        rclpy.shutdown()
if __name__ == '__main__':
    main()
