#!/usr/bin/env python3
# 将控制器里的关节名批量替换为你的命名：
#   python3 tools/configure_joint_names.py joint_a joint_b joint_c joint_d joint_e joint_f
import sys, re, pathlib
if len(sys.argv) != 7:
  print("用法: configure_joint_names.py j1 j2 j3 j4 j5 j6"); raise SystemExit(1)
j = sys.argv[1:]
src = pathlib.Path(__file__).resolve().parents[1]/"src"/"se3_int_impedance_controller.cpp"
text = src.read_text(encoding="utf-8")
# 替换 command 接口数组
text = re.sub(r'"joint1/effort".+?"joint6/effort"',
              f'"{j[0]}/effort","{j[1]}/effort","{j[2]}/effort","{j[3]}/effort","{j[4]}/effort","{j[5]}/effort"',
              text, flags=re.S)
# 替换 state 接口数组（position+velocity）
text = re.sub(r'"joint1/position".+?"joint6/velocity"',
              f'"{j[0]}/position","{j[1]}/position","{j[2]}/position","{j[3]}/position","{j[4]}/position","{j[5]}/position",'
              f'"{j[0]}/velocity","{j[1]}/velocity","{j[2]}/velocity","{j[3]}/velocity","{j[4]}/velocity","{j[5]}/velocity"',
              text, flags=re.S)
src.write_text(text, encoding="utf-8")
print("已更新 joint 接口名为：", j)
