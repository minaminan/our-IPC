#!/usr/bin/env python3
"""重复摆放小测判读：同一姿势多次摆放的一致性（动捕 vs 加速度）。

用法：
  python3 _s5_repeat_check.py <bag>

原理：每次静止摆放都用「动捕姿态 × 安装 C × 加速度方向」预测世界重力方向；
同一次摆放内它稳定，多次摆放间它必须保持一致（一致数据下与物理姿态变了
多少无关）。因此「两次摆放的隐含重力方向之差」(dImp) 就是不一致性的直接
量度，理想应为 0：
  - 失败样例（10-16 两轮同一姿势重新摆放）：dImp 0.92–1.37°
  - 干净对照（同一次摆放切两窗）：dImp 0.012°
验收目标：相近姿态配对（倾斜差 dAcc ≤ 8°）dImp ≤ 0.3°（一致数据下 dImp 对
姿态差不敏感、残余量级 ≪0.2°；dAcc 8–25° 的对仅作参考）。
"""
import sys

import numpy as np
import rosbag
from scipy.spatial.transform import Rotation as R

DEG = np.degrees
BIN = 0.2
STILL_SPEED = 2.0   # deg/s（分箱后）
MIN_STILL = 8.0     # s
EDGE = 0.5          # s，静止段两端裁剪
C_CAND = R.from_euler('xyz', [2.83, 0.53, -9.8], degrees=True)  # S1b 候选


def load(bag_path):
    O, G, A = [], [], []
    with rosbag.Bag(bag_path) as b:
        t0 = b.get_start_time()
        for topic, m, st in b.read_messages(
                topics=['/mocap/odom', '/cf2/rate_diag', '/cf2/imu_diag']):
            t = st.to_sec() - t0
            if topic == '/mocap/odom':
                q = m.pose.pose.orientation
                O.append([t, q.x, q.y, q.z, q.w])
            elif topic == '/cf2/rate_diag' and len(m.values) >= 6:
                G.append([t, *m.values[3:6]])
            elif topic == '/cf2/imu_diag' and len(m.values) == 3:
                A.append([t, *m.values])
    arr = lambda L: np.array(L, dtype=float)
    return arr(O), arr(G), arr(A)


def binned(o):
    t = o[:, 0]
    q = o[:, 1:5]
    starts = np.arange(t[0], t[-1], BIN)
    idx = np.append(np.searchsorted(t, starts), len(t))
    ts, qs = [], []
    for k in range(len(starts)):
        a, b = idx[k], idx[k + 1]
        if b - a < 2:
            continue
        qq = q[a:b]
        qq = np.where((qq @ qq[0])[:, None] < 0, -qq, qq)
        m0 = qq.mean(axis=0)
        ts.append(starts[k] + 0.5 * BIN)
        qs.append(m0 / np.linalg.norm(m0))
    return np.array(ts), R.from_quat(np.array(qs))


def find_stills(o):
    t, rot = binned(o)
    n = len(t)
    sp = DEG((rot[:-1].inv() * rot[1:]).magnitude()) / BIN
    runs, i = [], 0
    while i < n - 1:
        if sp[i] > STILL_SPEED:
            i += 1
            continue
        j = i
        while j + 1 < n - 1 and sp[j + 1] <= STILL_SPEED:
            j += 1
        t0, t1 = t[i] + EDGE, t[j + 1] - EDGE
        if t1 - t0 >= MIN_STILL:
            runs.append((t0, t1))
        i = j + 1
    return runs


def stats(o, g, a, t0, t1):
    so = (o[:, 0] >= t0) & (o[:, 0] <= t1)
    q = o[so, 1:5]
    q = np.where((q @ q[0])[:, None] < 0, -q, q)
    mq = q.mean(axis=0)
    mq /= np.linalg.norm(mq)
    rot = R.from_quat(mq)
    scat = DEG((R.from_quat(q).inv() * rot).magnitude())
    sa = (a[:, 0] >= t0) & (a[:, 0] <= t1)
    aa = a[sa, 1:4]
    am = aa.mean(axis=0)
    amn = am / np.linalg.norm(am)
    adev = DEG(np.arccos(np.clip(
        (aa / np.linalg.norm(aa, axis=1)[:, None]) @ amn, -1, 1)))
    sg = (g[:, 0] >= t0) & (g[:, 0] <= t1)
    gmax = float(np.linalg.norm(g[sg, 1:4], axis=1).max()) if sg.any() else float('nan')
    imp = rot.apply(C_CAND.apply(amn))
    return rot, amn, imp, float(np.percentile(scat, 90)), float(np.percentile(adev, 90)), gmax


bag = sys.argv[1]
o, g, a = load(bag)
runs = find_stills(o)
print('bag:', bag, '| 静止段 %d 个（≥%.0fs，角速率阈值 %.1f deg/s）' % (len(runs), MIN_STILL, STILL_SPEED))
print()
print(' # | t0~t1 (s)         | 时长 | mocap消散 | accel消散 | gyro_max | impl-g 倾斜@方位')
info = []
for k, (t0, t1) in enumerate(runs):
    rot, am, imp, sc, ad, gm = stats(o, g, a, t0, t1)
    e = rot.as_euler('zyx', degrees=True)
    ti = DEG(np.arccos(np.clip(imp[2], -1, 1)))
    az = DEG(np.arctan2(imp[1], imp[0]))
    info.append((t0, t1, rot, am, imp))
    print('%2d | %6.1f~%6.1f | %4.1fs | %7.3f | %7.3f | %7.2f | %5.2f @ %+6.1f（yaw %+6.1f）'
          % (k, t0, t1, t1 - t0, sc, ad, gm, ti, az, e[0]))

print()
print('相邻配对：dAtt=动捕姿态差 dAcc=倾斜(加速度)差 dImp=隐含重力方向差（理想≈0）')
print(' # | t(s)            | dAtt   | dAcc   | dImp   | 备注')
verdict = []      # (dImp, limit)
for k in range(len(info) - 1):
    t0a, t1a, ra, aa_, ia = info[k]
    t0b, t1b, rb, ab_, ib = info[k + 1]
    dAtt = DEG((ra.inv() * rb).magnitude())
    dAcc = DEG(np.arccos(np.clip(aa_ @ ab_, -1, 1)))
    dImp = DEG(np.arccos(np.clip(ia @ ib, -1, 1)))
    if dAcc <= 8.0:
        note = '相近姿态（判定，目标 0.3°）'
        verdict.append((dImp, 0.3))
    elif dAcc <= 25.0:
        note = '中等姿态差（参考，不计判定）'
    else:
        note = '跨姿态（不计判定）'
    print('%2d | %6.1f/%-6.1f | %6.3f | %6.3f | %6.3f | %s'
          % (k, t0a, t0b, dAtt, dAcc, dImp, note))

print()
if verdict:
    mx = max(v for v, _ in verdict)
    ok = all(v <= lim for v, lim in verdict)
    print('判定：参评配对 n=%d（倾斜差 ≤8°），隐含重力互差最大 %.3f°（目标 ≤0.3°）'
          % (len(verdict), mx))
    print('  参考：失败样例（同一姿势重新摆放）0.92–1.37°；干净对照 0.012°')
    print('→ %s' % ('PASS：重新摆放一致性良好，可重跑全协议。'
                    if ok else
                    'FAIL：重新摆放仍不一致——继续查标记座游隙 / 动捕侧（刚体标记拟合残差、标定）。'))
else:
    print('判定：没有“同倾斜”配对可判（需要同一姿势摆放 ≥2 次）。')
