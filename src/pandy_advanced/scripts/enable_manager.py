#!/usr/bin/env python3
# 作者: hll（联系: 1757853547@qq.com）
import rclpy, os, yaml
from rclpy.node import Node
from pandy_interfaces.srv import ParamRead, SystemOrder
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue

class EnableManager(Node):
    def __init__(self):
        super().__init__('pandy_enable_manager')
        cfg = self.declare_parameter('protocol_map','').value
        if not cfg or not os.path.exists(cfg):
            cfg = os.path.join(os.path.expanduser('~'),'pandyarm_fullstack_advanced','src','pandyarm_bringup','config','pandy_protocol_map.yaml')
        with open(cfg,'r',encoding='utf-8') as f:
            self.map = yaml.safe_load(f)
        self.bits = self.map.get('status_bits',{})
        regs = self.map.get('registers',{})
        self.addr_status = int(regs.get('status_word',{}).get('address',41001))
        self.cli_read = self.create_client(ParamRead, '/pandy_system/param_read')
        self.cli_order= self.create_client(SystemOrder, '/pandy_system/system_order')
        self.pub_diag = self.create_publisher(DiagnosticArray, '/diagnostics', 10)
        self.timer = self.create_timer(0.2, self.tick) # 定时频率约 5 Hz

    def ptype(self, tname): return {'u16':1,'s16':2,'u32':3,'s32':4,'float':0}.get(tname,1)

    def read_u16(self, nid, addr):
        if not self.cli_read.service_is_ready(): return None
        from pandy_interfaces.srv import ParamRead
        req = ParamRead.Request(); req.node_id=nid; req.address=addr; req.data_type=1
        fut = self.cli_read.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=0.05)
        return fut.result().u16 if fut.result() and fut.result().ok else None

    def send_order(self, nid, oname):
        cfg = self.map.get('orders',{}).get(oname, None)
        if not cfg: return False
        from pandy_interfaces.srv import SystemOrder
        req = SystemOrder.Request()
        req.node_id = nid; req.order_num = int(cfg['order_num']); req.order_flag = int(cfg.get('order_flag',0))
        fut = self.cli_order.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=0.1)
        return bool(fut.result() and fut.result().ok)

    def bit(self, val, name):
        b = int(self.bits.get(name, -1))
        if b < 0: return False
        return ((val >> b) & 1) != 0

    def tick(self):
        arr = DiagnosticArray()
        for nid in range(1,7):
            st = DiagnosticStatus(); st.name=f'enable_mgr_joint_{nid}'; st.level=DiagnosticStatus.OK; st.message='OK'
            val = self.read_u16(nid, self.addr_status)
            if val is None:
                st.level = DiagnosticStatus.WARN; st.message='NoStatus'
                arr.status.append(st); continue
            kv = []
            kv.append(KeyValue(key='status_word', value=str(val)))
            fault = self.bit(val, 'fault')
            enabled = self.bit(val, 'operation_enabled')
            switch_dis = self.bit(val, 'switch_on_disabled')
            if fault:
                st.level = DiagnosticStatus.ERROR; st.message='Fault'
            elif not enabled and not switch_dis:
                ok = self.send_order(nid, 'enable')
                st.message = 'EnableSent' if ok else 'EnableFailed'
                st.level = DiagnosticStatus.WARN if ok else DiagnosticStatus.ERROR
            elif switch_dis:
                ok = self.send_order(nid, 'quick_stop')
                st.message = 'QuickStopRelease' if ok else 'QS_Failed'
                st.level = DiagnosticStatus.WARN if ok else DiagnosticStatus.ERROR
            st.values = kv
            arr.status.append(st)
        self.pub_diag.publish(arr)

def main():
    rclpy.init(); rclpy.spin(EnableManager()); rclpy.shutdown()

if __name__ == '__main__':
    main()
