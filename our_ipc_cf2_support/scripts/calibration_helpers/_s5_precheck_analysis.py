#!/usr/bin/env python3
"""应用后地面预检判读：动捕姿态（修正前 raw / 修正后 raw×C）vs 机载姿态。

口径：
  - 静止段自动检测（0.2s 分箱、角速率 <2°/s、≥8s、边缘裁剪 0.5s）；
  - raw     = /mocap/odom 段内中位姿态（标记刚体），zyx euler 度
  - fixed   = raw × C（应用后的机身姿态；C 从官方 alignment JSON 读取）
  - onboard = /cf2/attitude_diag 段内中位 r/p/y（机载约定）
  - Δ = mocap − onboard（roll/pitch 为重点；yaw 参考可差任意角，仅显示）
  判读（只对“近水平且与主朝向相同（≤10°）”的段，|roll|、|pitch| ≤ 12°）：
    修正作用量 Δchange = (fix − onboard) − (raw − onboard) = fix − raw
    其模长 |Δchange| 应 ≈ |(C_roll, C_pitch)| = 2.805°（容差 0.15°）——
    直接验证“修正按 C 正确作用”；逐列值随朝向旋转，仅供参考。
    不同朝向段的 euler 作用量按朝向投影（不等于 C 分量），大倾角段受朝向/符号
    约定影响（历史已注明）——两者均仅列出、不判读。
  代码生效证据（本脚本之外）：启动打印 `[mocap] body align rpy=...`
        与 `rosparam get /our_ipc_node/mocap/body_align_rpy_deg` 回读。

用法：
  python3 _s5_precheck_analysis.py <precheck_bag> --c-json <alignment.json>
  （--c-json 必须与应用到 param_cf2_flight.yaml 的 C 一致）
"""
import argparse
import json

import numpy as np
import rosbag
from scipy.spatial.transform import Rotation as R

DEG = np.degrees


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bag')
    ap.add_argument('--c-json', default=None,
                    help='官方 alignment JSON；必须与应用到 param_cf2_flight.yaml 的 C 一致')
    args = ap.parse_args()

    if not args.c_json:
        raise SystemExit('需要 --c-json <alignment.json>：请传入当前应用 C 的来源 JSON')
    cj = json.load(open(args.c_json))
    rpy_c = cj['candidate_marker_from_body_rpy_deg']
    C = R.from_euler('xyz', rpy_c, degrees=True)

    O, T = [], []
    with rosbag.Bag(args.bag) as b:
        t0 = b.get_start_time()
        for topic, m, st in b.read_messages(
                topics=['/mocap/odom', '/cf2/attitude_diag']):
            t = st.to_sec() - t0
            if topic == '/mocap/odom':
                q = m.pose.pose.orientation
                O.append([t, q.x, q.y, q.z, q.w])
            elif topic == '/cf2/attitude_diag' and len(m.values) >= 3:
                T.append([t, *m.values[:3]])
    O = np.array(O)
    T = np.array(T)
    print('bag:', args.bag)
    print('odom %d 帧 | attitude_diag %d 帧 | C(rpy xyz)=%s'
          % (len(O), len(T), [round(v, 4) for v in rpy_c]))

    BIN, STILL, MINST, EDGE = 0.2, 2.0, 8.0, 0.5
    t = O[:, 0]
    starts = np.arange(t[0], t[-1], BIN)
    idx = np.append(np.searchsorted(t, starts), len(t))
    ts, qs = [], []
    for k in range(len(starts)):
        a, bnd = idx[k], idx[k + 1]
        if bnd - a < 2:
            continue
        qq = O[a:bnd, 1:5]
        qq = np.where((qq @ qq[0])[:, None] < 0, -qq, qq)
        m0 = qq.mean(axis=0)
        ts.append(starts[k] + 0.5 * BIN)
        qs.append(m0 / np.linalg.norm(m0))
    ts = np.array(ts)
    rot = R.from_quat(np.array(qs))
    sp = DEG((rot[:-1].inv() * rot[1:]).magnitude()) / BIN
    runs, i, n = [], 0, len(ts)
    while i < n - 1:
        if sp[i] > STILL:
            i += 1
            continue
        j = i
        while j + 1 < n - 1 and sp[j + 1] <= STILL:
            j += 1
        t0s, t1s = ts[i] + EDGE, ts[j + 1] - EDGE
        if t1s - t0s >= MINST:
            runs.append((t0s, t1s))
        i = j + 1

    def seg_rot(a0, a1):
        m = (t >= a0) & (t <= a1)
        qq = O[m, 1:5]
        qq = np.where((qq @ qq[0])[:, None] < 0, -qq, qq)
        mq = qq.mean(axis=0)
        return R.from_quat(mq / np.linalg.norm(mq))

    def seg_onboard(a0, a1):
        if not len(T):
            return None
        m = (T[:, 0] >= a0) & (T[:, 0] <= a1)
        return np.median(T[m, 1:4], axis=0) if m.any() else None

    print()
    print(' # | t0–t1 (s)       | raw euler(z,y,x)        | fix euler(z,y,x)        '
          '| onboard r/p/y    | Δraw(r,p)   | Δfix(r,p)')
    recs = []
    for k, (a0, a1) in enumerate(runs):
        rr = seg_rot(a0, a1)
        rf = rr * C
        er = rr.as_euler('zyx', degrees=True)
        ef = rf.as_euler('zyx', degrees=True)
        ob = seg_onboard(a0, a1)
        if ob is None:
            print(' %2d | %5.1f–%6.1f | %6.2f %6.2f %6.2f | %6.2f %6.2f %6.2f | (no onboard)'
                  % (k, a0, a1, er[0], er[1], er[2], ef[0], ef[1], ef[2]))
            continue
        ob_roll, ob_pitch, ob_yaw = ob[0], ob[1], ob[2]
        draw = np.array([er[2] - ob_roll, er[1] - ob_pitch])
        dfix = np.array([ef[2] - ob_roll, ef[1] - ob_pitch])
        level = (abs(er[2]) <= 12.0 and abs(er[1]) <= 12.0)
        recs.append((float(er[0]), draw, dfix, level))
        tag = '' if level else '  (大倾角，仅参考)'
        print(' %2d | %5.1f–%6.1f | %6.2f %6.2f %6.2f | %6.2f %6.2f %6.2f | '
              '%5.1f %5.1f %5.1f | %5.2f %5.2f | %5.2f %5.2f%s'
              % (k, a0, a1, er[0], er[1], er[2], ef[0], ef[1], ef[2],
                 ob_roll, ob_pitch, ob_yaw, draw[0], draw[1], dfix[0], dfix[1], tag))
    if recs:
        lv = [r for r in recs if r[3]]
        y0 = float(np.median([r[0] for r in lv])) if lv else float('nan')
        sel = [r for r in lv
               if abs(((r[0] - y0 + 180.0) % 360.0) - 180.0) <= 10.0] if lv else []
        print()
        print('近水平段 %d 个；取与中位朝向 %s 相差 ≤10° 的段 n=%d 作判据：'
              % (len(lv), ('%.1f°' % y0) if lv else '—', len(sel)))
        if sel:
            delta = np.array([r[2] - r[1] for r in sel])
            c_roll, c_pitch = rpy_c[0], rpy_c[1]
            target_mag = float(np.hypot(c_roll, c_pitch))
            md_m = float(np.median(np.hypot(delta[:, 0], delta[:, 1])))
            md_r = float(np.median(delta[:, 0]))
            md_p = float(np.median(delta[:, 1]))
            print('  修正作用量 |Δchange| 中位 = %.3f°（目标 |(C_roll, C_pitch)| = %.3f°，差 %+.3f°）'
                  % (md_m, target_mag, md_m - target_mag))
            print('  （逐列值随朝向旋转、仅供参考：roll %+.3f°，pitch %+.3f°）'
                  % (md_r, md_p))
            ok = abs(md_m - target_mag) < 0.15
            print('→ %s' % ('PASS：修正作用量大小与 C 一致（方向/量级正确）' if ok else
                            'CHECK：修正作用量与 C 不符——先核对参数/数据，勿上飞行'))
        else:
            print('  （无可判据段：需至少一个“与主朝向相同、近水平”的静止段）')
        print('注：与机载的绝对差含机载自身误差/融合影响，不作判据；不同朝向段的 '
              'euler 作用量按朝向投影，不并入；大倾角段受约定影响，不并入。')


if __name__ == '__main__':
    main()
