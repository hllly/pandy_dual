#!/usr/bin/env python3
import socket, struct, time
_CAN_FRAME_FMT = "=IB3x8s"
class CanOpenSocket:
    def __init__(self, interface='can0', timeout=0.1):
        self.iface = interface
        self.sock = socket.socket(socket.PF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        self.sock.settimeout(timeout)
        self.sock.bind((interface,))
    def send(self, can_id, data: bytes):
        dlc = len(data)
        if dlc > 8: raise ValueError("CAN DLC>8 not supported")
        data = data.ljust(8, b"\x00")
        frame = struct.pack(_CAN_FRAME_FMT, can_id, dlc, data)
        self.sock.send(frame)
    def recv(self, can_id_filter=None, timeout=None):
        if timeout is not None: self.sock.settimeout(timeout)
        try:
            frame = self.sock.recv(16)
        except socket.timeout:
            return None, None
        can_id, dlc, data = struct.unpack(_CAN_FRAME_FMT, frame)
        data = data[:dlc]
        if can_id_filter is not None and can_id != can_id_filter:
            return can_id, data
        return can_id, data
    def nmt_command(self, cmd, node_id):
        self.send(0x000, bytes([cmd & 0xFF, node_id & 0x7F]))
    def sdo_download_exp(self, node_id, index, subindex, data: bytes):
        n = len(data)
        if n not in (0,1,2,4): raise ValueError("Only expedited sizes 0,1,2,4 supported")
        cs_map = {0:0x20,1:0x2F,2:0x2B,4:0x23}
        cs = cs_map[n]
        payload = struct.pack("<BHB", cs, index, subindex) + data.ljust(4, b"\x00")
        self.send(0x600 + node_id, payload)
        t0 = time.time()
        while time.time()-t0 < 0.2:
            can_id, resp = self.recv(timeout=0.05)
            if can_id == 0x580 + node_id and resp and len(resp)>=8:
                if resp[0] == 0x60: return True
                elif resp[0] == 0x80: return False
        return False
    def sdo_upload_exp(self, node_id, index, subindex, size=4):
        payload = struct.pack("<BHB", 0x40, index, subindex) + b"\x00\x00\x00\x00"
        self.send(0x600 + node_id, payload)
        t0 = time.time()
        while time.time()-t0 < 0.2:
            can_id, resp = self.recv(timeout=0.05)
            if can_id == 0x580 + node_id and resp and len(resp)>=8:
                if (resp[0] & 0xF0) == 0x40:
                    expedited = (resp[0] & 0x02) != 0
                    n = 4 - ((resp[0] >> 2) & 0x03) if expedited else 4
                    return resp[4:4+n]
                elif resp[0] == 0x80:
                    return None
        return None
