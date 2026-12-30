#!/usr/bin/env python3
"""S5 应用核对：官方候选 C 的三方一致性（quat / euler / Rz*Ry*Rx 显式构造）。

用途：确认 C++ 侧按 R = Rz(yaw)·Ry(pitch)·Rx(roll)（scipy "xyz" extrinsic）
构造 C 与官方工具 candidate_* 字段完全一致（差异应为 ~1e-6° 级）。

用法：
  python3 _s5_apply_check.py [alignment.json]
"""
import json
import sys

import numpy as np
from scipy.spatial.transform import Rotation as R

path = sys.argv[1] if len(sys.argv) > 1 else \
    '/home/nan/S5/cf2_s5_ground_1016_153528_alignment.json'
d = json.load(open(path))
rpy = d['candidate_marker_from_body_rpy_deg']
quat = d['candidate_marker_from_body_quaternion_xyzw']

Rq = R.from_quat(quat)
R1 = R.from_euler('xyz', rpy, degrees=True)
a, b, c = np.radians(rpy)
R3 = R.from_euler('z', c) * R.from_euler('y', b) * R.from_euler('x', a)

print('source     :', path)
print('rpy(deg)   :', [round(v, 6) for v in rpy])
print('quat(xyzw) :', [round(v, 6) for v in Rq.as_quat()])
print('euler->quat:', [round(v, 6) for v in R1.as_quat()])
print('RzRyRx->quat:', [round(v, 6) for v in R3.as_quat()])
print('quat vs euler(deg=True) 差(deg): %.6f' % float(np.degrees((Rq.inv() * R1).magnitude())))
print('quat vs Rz*Ry*Rx        差(deg): %.6f' % float(np.degrees((Rq.inv() * R3).magnitude())))
print('euler vs Rz*Ry*Rx       差(deg): %.6f' % float(np.degrees((R1.inv() * R3).magnitude())))
