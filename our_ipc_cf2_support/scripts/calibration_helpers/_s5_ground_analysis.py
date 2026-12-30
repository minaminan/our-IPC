#!/usr/bin/env python3
"""S5 地面验证辅助分析（只读）：

1) 自动检出静止姿态段（规则与 diagnose_cf2_frame_alignment.py 一致），逐段输出：
   时间、朝向/倾斜、动捕与机载姿态差（机身系）、加速度一致性残差。
2) 应用形式对比：{I, C, C^-1, C_no-yaw, C_no-yaw^-1}——每种形式重拟合世界重力，
   报残差均方根，用于判定“右乘哪个、什么符号”。
3) 与原候选（如 S1b）并排对比。

用法：
  python3 _s5_ground_analysis.py <bag> --candidates <new.json> [<old.json> ...]
"""
import argparse
import json

import numpy as np
import rosbag
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation as R

WIN = 5.0
STEP = 1.0
SCAT_P90_MAX = 0.3
ACC_DISP_P90_MAX = 0.3
ACC_NORM_TOL = 0.03
GYRO_MAX = 3.0
MOCAP_GAP_MAX = 0.1
INERTIAL_GAP_MAX = 1.0
SEG_ROT_MERGE_DEG = 5.0
SEG_GAP_S = 3.0


def load(bag_path):
    odom, imu, gyro, att, sup = [], [], [], [], []
    with rosbag.Bag(bag_path) as bag:
        t0 = bag.get_start_time()
        for topic, m, st in bag.read_messages(topics=[
                '/mocap/odom', '/cf2/imu_diag', '/cf2/rate_diag',
                '/cf2/attitude_diag', '/cf2/supervisor']):
            t = st.to_sec() - t0
            if topic == '/mocap/odom':
                q = m.pose.pose.orientation
                odom.append([t, q.x, q.y, q.z, q.w])
            elif topic == '/cf2/imu_diag' and len(m.values) == 3:
                imu.append([t, *m.values])
            elif topic == '/cf2/rate_diag' and len(m.values) >= 6:
                gyro.append([t, *m.values[3:6]])
            elif topic == '/cf2/attitude_diag' and len(m.values) >= 3:
                att.append([t, *m.values[:3]])
            elif topic == '/cf2/supervisor' and len(m.values) == 1:
                sup.append([t, int(m.values[0])])
    arr = lambda L: np.array(L, dtype=float) if len(L) else np.zeros((0, 0))
    return arr(odom), arr(imu), arr(gyro), arr(att), arr(sup)


def find_segments(o, a, g):
    cands = []
    t_lo = max(o[0, 0], a[0, 0], g[0, 0])
    t_hi = min(o[-1, 0], a[-1, 0], g[-1, 0]) - WIN
    for lo in np.arange(t_lo, t_hi, STEP):
        oo = o[(o[:, 0] >= lo) & (o[:, 0] < lo + WIN)]
        aa = a[(a[:, 0] >= lo) & (a[:, 0] < lo + WIN)]
        gg = g[(g[:, 0] >= lo) & (g[:, 0] < lo + WIN)]
        if len(oo) < 100 or len(aa) < 10 or len(gg) < 10:
            continue
        if (np.diff(oo[:, 0]).max() > MOCAP_GAP_MAX
                or np.diff(aa[:, 0]).max() > INERTIAL_GAP_MAX
                or np.diff(gg[:, 0]).max() > INERTIAL_GAP_MAX):
            continue
        if np.linalg.norm(gg[:, 1:], axis=1).max() > GYRO_MAX:
            continue
        rots = R.from_quat(oo[:, 1:])
        center = rots.mean()
        scat = np.degrees((center.inv() * rots).magnitude())
        norms = np.linalg.norm(aa[:, 1:], axis=1)
        if np.any(np.abs(norms - 1) > ACC_NORM_TOL):
            continue
        acc = np.median(aa[:, 1:], axis=0)
        acc = acc / np.linalg.norm(acc)
        dirs = aa[:, 1:] / norms[:, None]
        disp = np.degrees(np.arccos(np.clip(dirs @ acc, -1, 1)))
        if np.percentile(scat, 90) > SCAT_P90_MAX or scat.max() > 1.0:
            continue
        if np.percentile(disp, 90) > ACC_DISP_P90_MAX:
            continue
        cands.append(dict(t0=lo, qm=center.as_quat(), acc=acc,
                          scat=float(np.percentile(scat, 90)),
                          disp=float(np.percentile(disp, 90))))
    # 按时间聚类为“姿态段”：与当前段起始朝向差 ≤5° 且间隔 ≤3 s 则并入
    segs = []
    for c in cands:
        rc = R.from_quat(c['qm'])
        if (segs and (c['t0'] - segs[-1]['t_last']) <= SEG_GAP_S
                and np.degrees((R.from_quat(segs[-1]['c0']).inv() * rc).magnitude()) <= SEG_ROT_MERGE_DEG):
            s = segs[-1]
            s['t_last'] = c['t0']
            s['n'] += 1
            if c['scat'] + c['disp'] < s['best']['scat'] + s['best']['disp']:
                s['best'] = c
        else:
            segs.append(dict(t_last=c['t0'], n=1, c0=c['qm'], best=c))
    return segs


def gravity_fit(quats, accs, form):
    pred = [R.from_quat(q).apply(form.apply(acc)) for q, acc in zip(quats, accs)]

    def res(p):
        gvec = np.array([p[0], p[1], np.sqrt(max(1e-12, 1 - p[0] ** 2 - p[1] ** 2))])
        return np.array([np.arccos(np.clip(v @ gvec, -1, 1)) for v in pred])

    sol = least_squares(res, [0.0, 0.0])
    rms = float(np.degrees(np.sqrt(np.mean(sol.fun ** 2))))
    gz = float(np.sqrt(max(1e-12, 1 - sol.x[0] ** 2 - sol.x[1] ** 2)))
    tilt = float(np.degrees(np.arccos(np.clip(gz, -1, 1))))
    return rms, tilt, sol.fun


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bag')
    ap.add_argument('--candidates', nargs='+', required=True)
    args = ap.parse_args()

    o, a, g, att, sup = load(args.bag)
    if not len(o) or not len(a) or not len(g):
        raise SystemExit('需要 /mocap/odom、/cf2/imu_diag、/cf2/rate_diag')
    armed = any(int(v) & 2 for _, v in sup) if len(sup) else None

    print('bag:', args.bag)
    print('samples: odom %d imu %d gyro %d att %d supervisor %d'
          % (len(o), len(a), len(g), len(att), len(sup)))
    print('armed_observed:', armed)

    segs = find_segments(o, a, g)
    print('stationary segments:', len(segs))
    if not segs:
        raise SystemExit('没有找到合格静止段')

    quats = [s['best']['qm'] for s in segs]
    accs = [s['best']['acc'] for s in segs]

    cands = []
    for cp in args.candidates:
        j = json.load(open(cp))
        if 'candidate_marker_from_body_quaternion_xyzw' not in j:
            print('candidate %s: 不可用（fit_identifiable=%s；rejection=%s）— 跳过'
                  % (cp.split('/')[-1], j.get('fit_identifiable'), j.get('rejection_reasons')))
            continue
        cands.append((cp, R.from_quat(j['candidate_marker_from_body_quaternion_xyzw']),
                      j['candidate_marker_from_body_rpy_deg']))
    for cp, cc, rpy in cands:
        print('candidate %s rpy_deg = %s' % (cp.split('/')[-1], [round(x, 2) for x in rpy]))
    if not cands:
        raise SystemExit('所有候选 JSON 都缺少 candidate_* 键（拟合未过门限）')

    C = cands[0][1]
    rpy = C.as_euler('xyz', degrees=True)
    C_rp = R.from_euler('xyz', [rpy[0], rpy[1], 0.0], degrees=True)
    forms = [('I', R.identity()), ('C', C), ('C^-1', C.inv()),
             ('C_no-yaw', C_rp), ('C_no-yaw^-1', C_rp.inv())]
    for cp, cc, _ in cands[1:]:
        forms.append(('C@' + cp.split('/')[-1][:20], cc))

    print()
    print('=== form test (refit world gravity per form; n=%d segments) ===' % len(segs))
    best_form = None
    best_rms = 1e9
    best_res = None
    for name, F in forms:
        rms, tilt, res = gravity_fit(quats, accs, F)
        print('  %-26s rms_resid = %6.3f deg | world gravity tilt = %5.2f deg' % (name, rms, tilt))
        if rms < best_rms:
            best_rms = rms
            best_form = name
            best_res = res
    print('  -> best: %s (%.3f deg)' % (best_form, best_rms))

    print()
    print('=== per-segment table ===')
    print('  # | t0(s)  | heading / pitch / roll (deg) | scat | accDisp | onboard r / p / y | d(M-O) x / y / z | resid')
    for i, s in enumerate(segs):
        qm = R.from_quat(s['best']['qm'])
        e = qm.as_euler('zyx', degrees=True)
        att_s = 'n/a'
        d_s = 'n/a'
        if len(att):
            tc = s['best']['t0'] + WIN / 2
            sel = att[np.abs(att[:, 0] - tc) < 2.5]
            if len(sel):
                om = np.median(sel[:, 1:4], axis=0)
                qo = (R.from_euler('z', om[2], degrees=True)
                      * R.from_euler('y', om[1], degrees=True)
                      * R.from_euler('x', om[0], degrees=True))
                de = (qm.inv() * qo).as_euler('xyz', degrees=True)
                att_s = '%+6.1f %+5.1f %+6.1f' % (om[0], om[1], om[2])
                d_s = '%+5.1f %+5.1f %+5.1f' % (de[0], de[1], de[2])
        print(' %3d | %6.1f | %+7.1f %+6.1f %+6.1f | %.2f | %6.2f | %s | %s | %.3f'
              % (i, s['best']['t0'], e[0], e[1], e[2], s['best']['scat'], s['best']['disp'],
                 att_s, d_s, np.degrees(best_res[i])))
    print()
    print('resid under best form: min %.3f max %.3f deg' % (
        float(np.degrees(best_res.min())), float(np.degrees(best_res.max()))))


if __name__ == '__main__':
    main()
