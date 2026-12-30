#!/usr/bin/env python3
"""world 竖直倾斜检测：静止窗内用机载加速度计 + 动捕姿态估重力方向（只读）。

模型与 S5 标定工具一致：
    g_world = R_world_marker * C_marker_body * a_hat_body
其中 a_hat_body 是静止时机载加速度计的方向（归一化，向上），C 取当前
`/our_ipc_node/mocap/body_align_rpy_deg`（R = Rz(yaw)·Ry(pitch)·Rx(roll)）。
静止时 g_world 应等于 world 的 +Z；其夹角就是“world 竖直倾斜”。

用途：动捕重标场地/重设 world 之后，单独确认新 world 的 z 轴是否仍竖直。
不需要重新拟合 C；C 用当前生效值即可。但若 C 本身已过期（重建刚体后参考
朝向变了），逐窗重力方向会彼此不一致、分位差变大——那说明要重做 S5 拟合，
不能把这个倾斜值当作 world 的问题。

用法：
  rosrun our_ipc_cf2_support world_vertical_tilt_check.py <bag>
  rosrun our_ipc_cf2_support world_vertical_tilt_check.py <bag> --window 4.0
  rosrun our_ipc_cf2_support world_vertical_tilt_check.py <bag> --c-rpy 2.7723 0.4298 -8.9089

bag 需要包含：/mocap/odom（或 /mocap_node/cf2/pose）+ /cf2/imu_diag
（acc.x/acc.y/acc.z）。飞机拆桨、DISARM，静置；任意姿态都行，多放几个
姿态更好（水平 + 两三个 ~20° 倾斜，各静置 ≥30 s）。

退出码：0=PASS（≤1°），1=WARN（1–2°），2=FAIL（>2° 或数据不足）。
"""

import argparse
import math
import re
import sys
from pathlib import Path

import numpy as np

DEFAULT_C_RPY = (2.7723434202013135, 0.42980799861489677, -8.908927321521912)

PARAM_REL = Path("our_ipc_cf2_support/config/param_cf2_flight.yaml")


# ---------------------------------------------------------------- 四元数工具
def q_normalize(q):
    q = np.asarray(q, dtype=float)
    n = np.linalg.norm(q)
    return q / n if n > 0 else np.array([0.0, 0.0, 0.0, 1.0])


def q_mult(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return np.array([
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    ])


def q_to_R(q):
    x, y, z, w = q_normalize(q)
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def rpy_to_q(roll_deg, pitch_deg, yaw_deg):
    r, p, y = [math.radians(v) for v in (roll_deg, pitch_deg, yaw_deg)]
    cr, sr = math.cos(r / 2), math.sin(r / 2)
    cp, sp = math.cos(p / 2), math.sin(p / 2)
    cy, sy = math.cos(y / 2), math.sin(y / 2)
    return np.array([
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    ])


def q_mean(qs):
    """主特征向量平均（对符号不敏感）。"""
    M = np.zeros((4, 4))
    for q in qs:
        q = q_normalize(q)
        M += np.outer(q, q)
    w, v = np.linalg.eigh(M)
    return q_normalize(v[:, np.argmax(w)])


def q_angle_deg(a, b):
    d = abs(float(np.dot(q_normalize(a), q_normalize(b))))
    d = max(-1.0, min(1.0, d))
    return math.degrees(2.0 * math.acos(d))


# ---------------------------------------------------------------- bag 读取
def load_pose(bag):
    """返回 [(t, q)]；优先 /mocap/odom，兼容 PoseStamped。"""
    out = []
    topics = bag.get_type_and_topic_info().topics
    if "/mocap/odom" in topics:
        for _, msg, t in bag.read_messages(topics=["/mocap/odom"]):
            o = msg.pose.pose.orientation
            out.append((t.to_sec(), np.array([o.x, o.y, o.z, o.w])))
    elif "/mocap_node/cf2/pose" in topics:
        for _, msg, t in bag.read_messages(topics=["/mocap_node/cf2/pose"]):
            o = msg.pose.orientation
            out.append((t.to_sec(), np.array([o.x, o.y, o.z, o.w])))
    else:
        raise SystemExit("[FAIL] bag 里没有 /mocap/odom 或 /mocap_node/cf2/pose")
    out.sort(key=lambda p: p[0])
    return out


def load_acc(bag):
    if "/cf2/imu_diag" not in bag.get_type_and_topic_info().topics:
        raise SystemExit("[FAIL] bag 里没有 /cf2/imu_diag（需要 acc.x/acc.y/acc.z）")
    out = []
    for _, msg, t in bag.read_messages(topics=["/cf2/imu_diag"]):
        v = list(msg.values)
        if len(v) < 3:
            continue
        a = np.array(v[:3], dtype=float)
        n = np.linalg.norm(a)
        if not np.isfinite(n) or n < 1e-6:
            continue
        out.append((t.to_sec(), a / n, n))
    out.sort(key=lambda p: p[0])
    return out


def pair(poses, accs, tol=0.15):
    """每个加速度计样本配最近一帧动捕姿态。"""
    pt = np.array([p[0] for p in poses])
    idx = np.searchsorted(pt, np.array([a[0] for a in accs]))
    idx = np.clip(idx, 1, len(poses) - 1)
    picked = []
    for (ta, a, norm), i in zip(accs, idx):
        lo, hi = i - 1, i
        j = lo if abs(pt[lo] - ta) <= abs(pt[hi] - ta) else hi
        if abs(pt[j] - ta) <= tol:
            picked.append((ta, poses[j][1], a, norm))
    return picked


# ---------------------------------------------------------------- 静止窗
def static_windows(samples, win_s, step_s, max_motion_deg, max_acc_std):
    if not samples:
        return []
    ts = np.array([s[0] for s in samples])
    t0, t1 = ts[0], ts[-1]
    out = []
    t = t0
    while t + win_s <= t1:
        idx = np.where((ts >= t) & (ts < t + win_s))[0]
        if len(idx) >= 4:
            qs = [samples[i][1] for i in idx]
            accs = np.array([samples[i][2] for i in idx])
            qm = q_mean(qs)
            motion = max(q_angle_deg(q, qm) for q in qs)
            acc_std = float(np.max(np.std(accs, axis=0)))
            if motion <= max_motion_deg and acc_std <= max_acc_std:
                out.append({
                    "t0": t,
                    "t1": t + win_s,
                    "n": len(idx),
                    "q": qm,
                    "acc": accs.mean(axis=0),
                    "motion_deg": motion,
                    "acc_norm": float(np.mean([samples[i][3] for i in idx])),
                })
        t += step_s
    return out


def _drop_settle_edges(windows, settle_s):
    """每段静置开头有一段“刚接触”的黏弹性恢复，读数窗口应放在后半段。"""
    if not windows or settle_s <= 0:
        return windows, 0
    kept, dropped = [], 0
    seg_start = None
    prev_end = None
    for w in windows:
        if prev_end is None or w["t0"] - prev_end > 2.5:
            seg_start = w["t0"]
        prev_end = w["t1"]
        if w["t0"] - seg_start < settle_s:
            dropped += 1
            continue
        kept.append(w)
    if not kept:          # 全被丢掉时（段很短）保留最后一段的最后两窗
        kept = windows[-2:]
        dropped = len(windows) - len(kept)
    return kept, dropped


def tilt_for(windows, c_q, sign=1.0):
    tilts = []
    g_sum = np.zeros(3)
    for w in windows:
        a = w["acc"]
        a = a / np.linalg.norm(a)
        g = q_to_R(q_mult(w["q"], c_q)).dot(sign * a)
        g = g / np.linalg.norm(g)
        g_sum += g
        tilts.append(math.degrees(math.acos(max(-1.0, min(1.0, g[2])))))
    return np.array(tilts), g_sum


def load_c_from_yaml(path):
    try:
        text = Path(path).read_text()
    except OSError:
        return None
    m = re.search(r"body_align_rpy_deg:\s*\[([^\]]+)\]", text)
    if not m:
        return None
    try:
        vals = [float(v) for v in m.group(1).split(",")]
    except ValueError:
        return None
    return tuple(vals) if len(vals) == 3 else None


def _segment(windows, tilts):
    segs, cur, prev_end = [], [], None
    for w, t in zip(windows, tilts):
        if prev_end is not None and w["t0"] - prev_end > 2.5:
            segs.append(cur)
            cur = []
        cur.append((w, t))
        prev_end = w["t1"]
    if cur:
        segs.append(cur)
    out = []
    for s in segs:
        vals = np.array([x[1] for x in s])
        out.append((s[0][0]["t0"], s[-1][0]["t1"], len(s), float(np.median(vals))))
    return out


def main():
    ap = argparse.ArgumentParser(description="world 竖直倾斜检测（静止窗 + 加速度计）")
    ap.add_argument("bag")
    ap.add_argument("--c-rpy", nargs=3, type=float, metavar=("ROLL", "PITCH", "YAW"),
                    help="当前 body_align（度）；默认读 param_cf2_flight.yaml")
    ap.add_argument("--param-yaml", default=str(Path(__file__).resolve().parents[2] / PARAM_REL),
                    help="param_cf2_flight.yaml 路径（用于读当前 C）")
    ap.add_argument("--window", type=float, default=4.0, help="静止窗长度，默认 4 s")
    ap.add_argument("--step", type=float, default=2.0, help="窗步长，默认 2 s")
    ap.add_argument("--max-motion-deg", type=float, default=0.50, help="窗内姿态最大偏离")
    ap.add_argument("--max-acc-std", type=float, default=0.010, help="窗内归一化加速度标准差上限")
    ap.add_argument("--settle", type=float, default=8.0,
                    help="每段静置开头丢弃的秒数（热熔胶黏弹性恢复），默认 8 s")
    ap.add_argument("--sign", type=float, default=1.0, choices=(1.0, -1.0),
                    help="加速度计符号约定（默认 +1，即静止时指向上）")
    args = ap.parse_args()

    c_rpy = tuple(args.c_rpy) if args.c_rpy else load_c_from_yaml(args.param_yaml)
    if c_rpy is None:
        c_rpy = DEFAULT_C_RPY
        src = "内置默认"
    else:
        src = "命令行" if args.c_rpy else str(args.param_yaml)
    c_q = rpy_to_q(*c_rpy)  # R = Rz(yaw)·Ry(pitch)·Rx(roll)，与官方工具 as_euler('xyz') 一致

    import rosbag
    with rosbag.Bag(args.bag) as bag:
        poses = load_pose(bag)
        accs = load_acc(bag)

    samples = pair(poses, accs)
    if len(samples) < 20:
        raise SystemExit("[FAIL] 有效配对样本太少（%d），检查 bag 是否同时含动捕与 imu_diag"
                         % len(samples))
    t_ref = samples[0][0]

    windows = static_windows(samples, args.window, args.step,
                             args.max_motion_deg, args.max_acc_std)
    print("=" * 74)
    print("world 竖直倾斜检测  %s" % args.bag)
    print("配对样本 %d（动捕 %d / imu %d），静止窗 %d 个（窗长 %.1f s）"
          % (len(samples), len(poses), len(accs), len(windows), args.window))
    print("C（rpy, deg） = [%.4f, %.4f, %.4f]  来源: %s" % (c_rpy[0], c_rpy[1], c_rpy[2], src))
    if not windows:
        raise SystemExit("[FAIL] 没有找到静止窗：确认拆桨、DISARM、静置 ≥30 s")

    windows, dropped = _drop_settle_edges(windows, args.settle)
    print("每段开头丢弃 %.1f s：剔除 %d 窗，参与判定 %d 窗" % (args.settle, dropped, len(windows)))

    tilts, g_sum = tilt_for(windows, c_q, args.sign)
    g = g_sum / np.linalg.norm(g_sum)
    tilt_mean = math.degrees(math.acos(max(-1.0, min(1.0, g[2]))))
    segs = _segment(windows, tilts)
    seg_vals = np.array([s[3] for s in segs])
    tilt = float(np.median(seg_vals))
    if len(seg_vals) >= 5:
        spread = float(np.percentile(seg_vals, 90) - np.percentile(seg_vals, 10))
    else:
        spread = float(seg_vals.max() - seg_vals.min())

    print("-" * 74)
    print("静置段 tilt：中位 %.3f°  段间极差 %.3f°  共 %d 段" % (tilt, spread, len(segs)))
    for i, (t0, t1, n, val) in enumerate(segs):
        print("  段%-2d  t=%7.1f–%7.1f s  n=%2d  tilt=%.3f°"
              % (i + 1, t0 - t_ref, t1 - t_ref, n, val))
    print("-" * 74)
    print("重力方向（world，矢量平均） = [%+.4f, %+.4f, %+.4f]" % tuple(g))
    print("world 竖直倾斜：段中位 %.3f°（矢量平均 %.3f°）" % (tilt, tilt_mean))
    print("-" * 74)

    level = 0 if tilt <= 1.0 else (1 if tilt <= 2.0 else 2)
    if spread > 1.0:
        level = max(level, 1)
        print("注意：段间极差 %.2f° > 1°——若不是多姿态下的加速度计残差（正常 0.2–0.7°），"
              "则应怀疑 C 已过期或测量期间被碰" % spread)
    print("判定: %s（≤1° PASS，1–2° WARN，>2° FAIL）" % ("PASS", "WARN", "FAIL")[level])
    print("提示：倾斜 >2° 应先在动捕里把 world 调平；不要在控制器里加补偿。")
    print("=" * 74)
    return level


if __name__ == "__main__":
    sys.exit(main())
