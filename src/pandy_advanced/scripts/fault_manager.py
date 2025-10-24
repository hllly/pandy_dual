#!/usr/bin/env python3
# 作者: hll（联系: 1757853547@qq.com）
import rclpy, yaml, os
from rclpy.node import Node
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from pandy_interfaces.srv import ParamRead, SystemOrder, ResetFault
from pandy_interfaces.msg import FaultState

class FaultManager(Node):
    def __init__(self):
        super().__init__('pandy_fault_manager')
        cfg_path = self.declare_parameter('protocol_map', '').value
        if not cfg_path or not os.path.exists(cfg_path):
            cfg_path = os.path.join(os.path.expanduser('~'), 'pandyarm_fullstack_advanced', 'src', 'pandyarm_bringup', 'config', 'pandy_protocol_map.yaml')
        with open(cfg_path, 'r', encoding='utf-8') as f:
            self.map = yaml.safe_load(f)
        self.params = self.map.get('faults',{}).get('params', [])
        self.clear_cfg = self.map.get('faults',{}).get('clear', {'order_num':6, 'order_flag':0})
        self.cli_read = self.create_client(ParamRead, '/pandy_system/param_read')
        self.cli_order = self.create_client(SystemOrder, '/pandy_system/system_order')
        self.pub_diag = self.create_publisher(DiagnosticArray, '/diagnostics', 10)
        self.pub_fault = self.create_publisher(FaultState, 'pandy/fault_state', 10)
        self.srv_reset = self.create_service(ResetFault, 'pandy/reset_fault', self.on_reset)
        self.create_timer(0.2, self.tick) # 定时频率约 5 Hz
        self.get_logger().info(f'FaultManager polling {len(self.params)} registers')

    def param_type_to_enum(self, t):
        return {'u16':1, 's16':2, 'u32':3, 's32':4, 'float':0}.get(t, 1)

    def tick(self):
        if not self.cli_read.service_is_ready(): return
        arr = DiagnosticArray()
        fs = FaultState()
        for nid in range(1,7):
            st = DiagnosticStatus()
            st.name = f'joint_{nid}'
            st.level = DiagnosticStatus.OK
            st.message = 'OK'
            kvs = []
            for p in self.params:
                req = ParamRead.Request()
                req.node_id = nid
                req.address = int(p['address'])
                t = p.get('data_type','u16')
                req.data_type = self.param_type_to_enum(t)
                fut = self.cli_read.call_async(req)
                rclpy.spin_until_future_complete(self, fut, timeout_sec=0.05)
                val = None
                if fut.result() and fut.result().ok:
                    if t=='u16': val = fut.result().u16
                    elif t=='s16': val = fut.result().s16
                    elif t=='u32': val = fut.result().u32
                    elif t=='s32': val = fut.result().s32
                    else: val = int(fut.result().f32)
                else:
                    val = -1
                    st.level = DiagnosticStatus.WARN
                    st.message = 'ReadError'
                kvs.append(KeyValue(key=p['name'], value=str(val)))
                if p['name']=='fault_code':
                    while len(fs.fault_code)<nid: fs.fault_code.append(0)
                    fs.fault_code[nid-1] = int(val) if val is not None else 0
                if p['name']=='warning_code':
                    while len(fs.warning_code)<nid: fs.warning_code.append(0)
                    fs.warning_code[nid-1] = int(val) if val is not None else 0
            st.values = kvs
            arr.status.append(st)
        self.pub_diag.publish(arr)
        self.pub_fault.publish(fs)

    def on_reset(self, req, resp):
        if not self.cli_order.service_is_ready():
            resp.ok = False; return resp
        order_num = int(self.clear_cfg.get('order_num',6))
        order_flag= int(self.clear_cfg.get('order_flag',0))
        target_nodes = range(1,7) if req.all_joints else [1]
        ok_all = True
        for nid in target_nodes:
            r = SystemOrder.Request()
            r.node_id = nid
            r.order_num = order_num
            r.order_flag = order_flag
            fut = self.cli_order.call_async(r)
            rclpy.spin_until_future_complete(self, fut, timeout_sec=0.2)
            ok = getattr(fut.result(),'ok',False) if fut.result() else False
            ok_all = ok_all and ok
        resp.ok = ok_all
        return resp

def main():
    rclpy.init(); rclpy.spin(FaultManager()); rclpy.shutdown()
if __name__=='__main__':
    main()
