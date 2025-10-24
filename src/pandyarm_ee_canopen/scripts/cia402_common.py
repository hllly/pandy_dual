#!/usr/bin/env python3
import time, struct
IDX_CONTROLWORD = 0x6040
IDX_STATUSWORD  = 0x6041
IDX_MODES       = 0x6060
IDX_MODES_DISP  = 0x6061
IDX_TARGET_POS  = 0x607A
IDX_PROFILE_VEL = 0x6081
IDX_PROFILE_ACC = 0x6083
IDX_PROFILE_DEC = 0x6084
IDX_TARGET_TOR  = 0x6071
IDX_TARGET_VEL  = 0x60FF
MODE_PROFILE_POS = 1
MODE_VELOCITY    = 3
MODE_TORQUE      = 4
MODE_HOMING      = 6
MODE_CYCLIC_SYNC_POS = 8
def u16(v): return struct.pack('<H', v & 0xFFFF)
def s16(v): return struct.pack('<h', int(v))
def u32(v): return struct.pack('<I', v & 0xFFFFFFFF)
def s32(v): return struct.pack('<i', int(v))
def enable_operation(sock, nid, timeout=1.0):
    sock.sdo_download_exp(nid, IDX_CONTROLWORD, 0, u16(0x0006))
    time.sleep(0.01)
    sock.sdo_download_exp(nid, IDX_CONTROLWORD, 0, u16(0x0007))
    time.sleep(0.01)
    sock.sdo_download_exp(nid, IDX_CONTROLWORD, 0, u16(0x000F))
    t0 = time.time()
    while time.time()-t0 < timeout:
        st = sock.sdo_upload_exp(nid, IDX_STATUSWORD, 0)
        if st and len(st)>=2:
            sv = int.from_bytes(st, 'little', signed=False)
            if sv & 0x0004 and sv & 0x0002 and sv & 0x0001 and sv & 0x0008:
                return True
        time.sleep(0.01)
    return False
def set_mode(sock, nid, mode):
    return sock.sdo_download_exp(nid, IDX_MODES, 0, bytes([mode & 0xFF]))
def move_profile_position(sock, nid, target_counts, start_immediate=True):
    ok1 = sock.sdo_download_exp(nid, IDX_TARGET_POS, 0, s32(target_counts))
    cw = 0x001F if start_immediate else 0x001F
    ok2 = sock.sdo_download_exp(nid, IDX_CONTROLWORD, 0, u16(cw))
    return ok1 and ok2
def wait_target_reached(sock, nid, timeout=5.0):
    t0=time.time()
    while time.time()-t0 < timeout:
        st = sock.sdo_upload_exp(nid, IDX_STATUSWORD, 0)
        if st and len(st)>=2:
            sv = int.from_bytes(st, 'little', signed=False)
            if (sv & (1<<10)) != 0:
                return True
        time.sleep(0.01)
    return False
