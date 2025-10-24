#!/usr/bin/env python3
# 作者: hll（联系: 1757853547@qq.com）
import struct

def to_u16(x): 
    x = int(round(x)) & 0xFFFF
    return x

def to_s16(x):
    x = int(round(x))
    if x < 0: x = (1<<16) + x
    return x & 0xFFFF

def to_u32(x):
    x = int(round(x)) & 0xFFFFFFFF
    return x

def to_s32(x):
    x = int(round(x))
    if x < 0: x = (1<<32) + x
    return x & 0xFFFFFFFF

def put_le(payload, offset, bts):
    for i, b in enumerate(bts):
        payload[offset+i] = b

def pack_field(payload, field_name, v, spec):
    t = spec['type']
    off = spec['offset']
    scale = float(spec.get('scale', 1.0))
    val = v * scale
    if t == 'f32':
        put_le(payload, off, struct.pack('<f', float(val)))
    elif t == 'u16':
        put_le(payload, off, struct.pack('<H', to_u16(val)))
    elif t == 's16':
        put_le(payload, off, struct.pack('<h', int(round(val))))
    elif t == 'u32':
        put_le(payload, off, struct.pack('<I', to_u32(val)))
    elif t == 's32':
        put_le(payload, off, struct.pack('<i', int(round(val))))
    else:
        raise ValueError(f'Unknown type {t} for {field_name}')

def build_frames(mode_cfg, values_dict):
    # 按模式配置将字段拼装成 8 字节帧列表
    frames = []
    for f in mode_cfg.get('frames', []):
        payload = bytearray([0]*8)
        for spec in f.get('fields', []):
            name = spec['name']
            if name not in values_dict:
                raise KeyError(f'Missing field {name} for frame packing')
            pack_field(payload, name, values_dict[name], spec)
        frames.append( (int(f['cmd_id']), bytes(payload)) )
    return frames
