#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Read-only mocap/onboard attitude comparison from a prop-off bag.

Requires a stationary baseline window (first 8 seconds by default), then slow
rotations around roll, pitch, yaw. A physical level reference is needed to
calibrate mounting axes; merely resting on a desk does not provide one.
Firmware Euler pitch is negated for RH comparison;
gyro.x/y/z already form RH body angular rates. No correction is written.
"""
import argparse
import json
from pathlib import Path

import numpy as np
import rosbag
from scipy.spatial.transform import Rotation


def nearest(times, t):
    i = np.searchsorted(times, t)
    choices = [j for j in (i-1, i) if 0 <= j < len(times)]
    return min(choices, key=lambda j: abs(times[j]-t)) if choices else None


def attitude_summary(rotations):
    """Descriptive baseline statistics; no inferred mounting correction."""
    if not len(rotations):
        return {"samples": 0}
    rpy = np.degrees(np.unwrap(rotations.as_euler("xyz"), axis=0))
    center = rotations.mean()
    distance = np.degrees((center.inv() * rotations).magnitude())
    return {"samples": len(rotations),
            "rpy_median_deg": np.median(rpy, axis=0).tolist(),
            "rpy_p05_deg": np.percentile(rpy, 5, axis=0).tolist(),
            "rpy_p95_deg": np.percentile(rpy, 95, axis=0).tolist(),
            "rotation_scatter_p90_deg": float(np.percentile(distance, 90))}


def source_diagnostics(o, a, g, acceleration, lo, hi, log_delay):
    """Compare each sensor separately, so variable mocap error is not hidden
    inside a single mean offset. Gravity has no yaw reference. These diagnostics
    do not relax the existing acceptance rules or establish a physical level.
    """
    mocap, onboard, pair_times = [], [], []
    for row in a:
        if not lo <= row[0] <= hi:
            continue
        oi, gi = nearest(o[:, 0], row[0]-log_delay), nearest(g[:, 0], row[0])
        if (oi is None or gi is None or abs(o[oi, 0]-(row[0]-log_delay)) > .1
                or abs(g[gi, 0]-row[0]) > .15 or np.linalg.norm(g[gi, 4:7]) > 3):
            continue
        mocap.append(o[oi, 1:5])
        onboard.append([row[1], -row[2], row[3]])
        pair_times.append(row[0])
    if not mocap:
        return {"samples": 0, "note": "没有足够匹配记录比较来源"}
    rm = Rotation.from_quat(mocap)
    rb = Rotation.from_euler("xyz", onboard, degrees=True)
    summaries = {"mocap": attitude_summary(rm), "onboard": attitude_summary(rb)}
    windows = []
    pair_times = np.asarray(pair_times)
    for start in np.arange(lo, hi, 5.):
        use = (pair_times >= start) & (pair_times < min(start+5., hi))
        if use.sum() < 3:
            continue
        windows.append({"start_in_baseline_s": float(start-lo),
                        "end_in_baseline_s": float(min(start+5., hi)-lo),
                        "mocap": attitude_summary(rm[use]),
                        "onboard": attitude_summary(rb[use])})
    # Use an independent acceleration measurement at each timestamp, not the
    # median of two unmatched streams. No estimate of heading can use gravity.
    gravity_angles, gravity_errors = [], []
    for row in acceleration:
        if not lo <= row[0] <= hi:
            continue
        oi, ai, gi = (nearest(data[:, 0], row[0]-delay)
                      for data, delay in ((o, log_delay), (a, 0), (g, 0)))
        if (oi is None or ai is None or gi is None
                or abs(o[oi, 0]-(row[0]-log_delay)) > .1
                or abs(a[ai, 0]-row[0]) > .15 or abs(g[gi, 0]-row[0]) > .15
                or np.linalg.norm(g[gi, 4:7]) > 3):
            continue
        acc = np.asarray(row[1:4]); norm = np.linalg.norm(acc)
        if not np.isfinite(acc).all() or not .8 <= norm <= 1.2:
            continue
        direction = acc/norm
        marker = Rotation.from_quat(o[oi, 1:5])
        board = Rotation.from_euler("xyz", a[ai, 1:4]*[1, -1, 1], degrees=True)
        gravity_errors.append([np.degrees(np.arccos(np.clip(
            rot.inv().apply([0, 0, 1]) @ direction, -1, 1))) for rot in (marker, board)])
        gravity_angles.append(np.degrees([np.arctan2(acc[1], acc[2]),
                              np.arctan2(-acc[0], np.hypot(acc[1], acc[2]))]))
    if gravity_angles:
        angles, errors = np.asarray(gravity_angles), np.asarray(gravity_errors)
        summaries["gravity"] = {
            "samples": len(angles), "roll_pitch_median_deg": np.median(angles, axis=0).tolist(),
            "roll_pitch_p05_deg": np.percentile(angles, 5, axis=0).tolist(),
            "roll_pitch_p95_deg": np.percentile(angles, 95, axis=0).tolist(),
            "mocap_tilt_disagreement_median_deg": float(np.median(errors[:, 0])),
            "onboard_tilt_disagreement_median_deg": float(np.median(errors[:, 1])),
            "note": "重力只比较倾斜方向，不能确定yaw；未验证加速度计标定或机体物理水平"}
    return {"samples": len(mocap), "sources": summaries, "subwindows": windows,
            "note": "同一静置窗口按来源拆分；台面是否水平不能由本统计证明，未生成姿态补偿"}


def telemetry_timing(records, lo, hi):
    """Firmware/host clocks are compared via intervals, never mixed as epochs."""
    result = {}
    for topic, rows in records.items():
        array = np.asarray([row for row in rows if lo <= row[0] <= hi])
        if len(array) < 2:
            result[topic] = {"samples": len(array)}
            continue
        host_delta, device_delta = np.diff(array[:, 0]), np.diff(array[:, 1])
        item = {"samples": len(array), "max_receive_gap_s": float(host_delta.max())}
        # Some synthetic/old messages have a zero header. Do not infer packet
        # loss from it, or treat a reset of firmware uptime as valid clock data.
        if np.all(array[:, 1] > 0) and np.all(device_delta > 0):
            period = float(np.median(device_delta))
            item.update({"median_firmware_interval_s": period,
                         "max_firmware_gap_s": float(device_delta.max()),
                         "receive_minus_uptime_span_s": float(np.ptp(array[:, 0]-array[:, 1])),
                         "estimated_missing_intervals": int(np.maximum(
                             np.rint(device_delta/period)-1, 0).sum())})
        result[topic] = item
    return result


def analyze(path, baseline_seconds=8.0, log_delay=.03, baseline_start=0.0,
            marker_body_rpy_deg=None):
    odom, attitude, rates, supervisor, acceleration = [], [], [], [], []
    log_timing = {}
    with rosbag.Bag(path) as bag:
        start = bag.get_start_time()
        for topic, msg, stamp in bag.read_messages(topics=[
                "/mocap/odom", "/cf2/attitude_diag", "/cf2/rate_diag", "/cf2/supervisor", "/cf2/imu_diag"]):
            t = stamp.to_sec()
            if topic != "/mocap/odom" and hasattr(msg, "header"):
                log_timing.setdefault(topic, []).append((t, msg.header.stamp.to_sec()))
            if topic == "/mocap/odom":
                q = msg.pose.pose.orientation
                odom.append((t, q.x, q.y, q.z, q.w))
            elif topic == "/cf2/attitude_diag" and len(msg.values) == 6:
                attitude.append((t, *msg.values))
            elif topic == "/cf2/rate_diag" and len(msg.values) == 6:
                rates.append((t, *msg.values))
            elif topic == "/cf2/supervisor" and len(msg.values) == 1:
                supervisor.append(int(msg.values[0]))
            elif topic == "/cf2/imu_diag" and len(msg.values) == 3:
                acceleration.append((t, *msg.values))
    if not odom or not attitude or not rates:
        raise ValueError("需要 odom、attitude_diag 和 rate_diag 三路记录")
    o, a, g = (np.array(rows, dtype=float) for rows in (odom, attitude, rates))
    o, a, g = (x[x[:, 0].argsort()] for x in (o, a, g))
    norms = np.linalg.norm(o[:, 1:5], axis=1)
    if not np.isfinite(o).all() or np.any(abs(norms-1) > .05):
        raise ValueError("动捕四元数含异常值，先修复定位输入")
    if marker_body_rpy_deg is not None:
        correction=np.asarray(marker_body_rpy_deg,dtype=float)
        if correction.shape!=(3,) or not np.isfinite(correction).all():
            raise ValueError('C requires three finite Euler angles in degrees')
        # Same convention as the task controller: R_world_body = R_world_marker * C.
        # Transform only the offline analysis array. The original bag and ROS
        # parameters are never changed; default None preserves old analyses.
        o[:,1:5]=(Rotation.from_quat(o[:,1:5])*Rotation.from_euler('xyz',correction,degrees=True)).as_quat()
    rotation = Rotation.from_quat(o[:, 1:5])
    baseline_bias = []
    baseline_times = []
    baseline_rejected = {"unmatched_odom_or_gyro": 0, "gyro_motion": 0}
    for row in a:
        if not start + baseline_start <= row[0] <= start + baseline_start + baseline_seconds:
            continue
        oi = nearest(o[:, 0], row[0]-log_delay)
        gi = nearest(g[:, 0], row[0])
        if oi is None or gi is None or abs(o[oi, 0]-(row[0]-log_delay)) > .1 or abs(g[gi, 0]-row[0]) > .15:
            baseline_rejected["unmatched_odom_or_gyro"] += 1
            continue
        if np.linalg.norm(g[gi, 4:7]) > 3.0:
            baseline_rejected["gyro_motion"] += 1
            continue
        onboard = Rotation.from_euler("ZYX", [row[3], -row[2], row[1]], degrees=True)
        baseline_bias.append((onboard.inv()*rotation[oi]).as_rotvec()*180/np.pi)
        baseline_times.append(row[0])

    pairs = []
    for row in g:
        t = row[0]-log_delay
        lo, hi = nearest(o[:, 0], t-.10), nearest(o[:, 0], t+.10)
        if lo is None or hi is None or hi <= lo:
            continue
        dt = o[hi, 0]-o[lo, 0]
        if not .15 <= dt <= .25:
            continue
        omega = (rotation[lo].inv()*rotation[hi]).as_rotvec()/dt*180/np.pi
        if np.isfinite(omega).all() and np.isfinite(row[4:7]).all():
            pairs.append(np.r_[omega, row[4:7]])
    axes = []
    for axis, name in enumerate(("roll", "pitch", "yaw")):
        # Use motion excitation, not static noise, to decide axis directions.
        p = np.array(pairs)
        other_axes = [j for j in range(3) if j != axis]
        use = ((abs(p[:, axis]) >= 5) & (abs(p[:, axis]) <= 90)
               & (np.linalg.norm(p[:, other_axes], axis=1) <= np.maximum(3, .5*abs(p[:, axis])))) if len(p) else []
        selected = p[use] if len(p) else np.empty((0, 6))
        item = {"axis": name, "motion_samples": len(selected)}
        positive = int(np.sum(selected[:, axis] > 0))
        negative = int(np.sum(selected[:, axis] < 0))
        item.update({"positive_motion_samples": positive, "negative_motion_samples": negative})
        if (positive >= 5 and negative >= 5
                and np.std(selected[:, axis]) > 2 and np.std(selected[:, axis+3]) > 2):
            x, y = selected[:, axis], selected[:, axis+3]
            gain = float(np.dot(x, y)/np.dot(x, x))
            corr = float(np.corrcoef(x, y)[0, 1])
            item.update({"gyro_over_mocap_gain": gain, "correlation": corr,
                         "result": "方向/幅值基本一致" if corr >= .8 and .7 <= gain <= 1.3 else "需要复核轴向/延迟/姿态估计"})
        else:
            item["result"] = "没有足够正负缓慢转动，不能验收该轴"
        axes.append(item)
    baseline_ok = False
    duration = baseline_times[-1]-baseline_times[0] if baseline_times else 0.0
    max_gap = float(np.diff(baseline_times).max()) if len(baseline_times) >= 2 else None
    reasons = []
    if len(baseline_bias) < 10 or duration < 5:
        reasons.append("有效静置样本不足10条或跨度不足5秒")
    if max_gap is not None and max_gap > .35:
        reasons.append("有效姿态/gyro配对空窗 %.3f s 超过0.35 s；包含缺帧和匹配拒绝，不等于飞机未静置" % max_gap)
    baseline = {"samples": len(baseline_bias), "duration_s": duration,
                "window_start_s": baseline_start, "window_length_s": baseline_seconds,
                "max_valid_sample_gap_s": max_gap, "rejected_samples": baseline_rejected,
                "gap_definition": "通过姿态/odom/gyro配对及静置筛选后，相邻有效样本的时间间隔；各话题原始空窗见baseline_telemetry"}
    # Always expose the observed offset when there are enough samples. A log
    # gap invalidates acceptance but must not hide a systematic zero mismatch.
    if len(baseline_bias) >= 10:
        bias = np.median(baseline_bias, axis=0)
        spread = float(np.quantile(np.linalg.norm(np.array(baseline_bias)-bias, axis=1), .9))
        norm = float(np.linalg.norm(bias))
        baseline.update({"mocap_minus_onboard_rotation_deg": bias.tolist(),
                         "relative_rotation_magnitude_deg": norm,
                         "bias_residual_p90_deg": spread,
                         "offset_usage": "仅诊断，不自动写入姿态补偿"})
        if norm > 2:
            reasons.append("静止相对姿态差 %.3f度 超过2度" % norm)
        if spread > .5:
            reasons.append("零位差散布P90 %.3f度 超过0.5度" % spread)
    baseline_ok = not reasons
    baseline.update({"failure_reasons": reasons,
                     "result": "零位差异较小" if baseline_ok else "静置基线未通过；请按具体原因排查"})
    armed = any(info & 2 for info in supervisor) if supervisor else None
    ground_valid = (len(supervisor) >= 10 and not armed and baseline_ok
                    and all(a["result"] == "方向/幅值基本一致" for a in axes))
    gravity = {"result": "缺少imu_diag；无法独立比较静置重力方向与姿态估计"}
    acc_static = []
    for row in acceleration:
        if not start + baseline_start <= row[0] <= start + baseline_start + baseline_seconds:
            continue
        gi = nearest(g[:, 0], row[0])
        if gi is None or abs(g[gi, 0]-row[0]) > .15 or np.linalg.norm(g[gi, 4:7]) > 3:
            continue
        norm = np.linalg.norm(row[1:4])
        if np.isfinite(row).all() and .8 <= norm <= 1.2:
            acc_static.append(row[1:4])
    if len(acc_static) >= 10:
        acc = np.median(acc_static, axis=0)
        roll = float(np.degrees(np.arctan2(acc[1], acc[2])))
        pitch = float(np.degrees(np.arctan2(-acc[0], np.hypot(acc[1], acc[2]))))
        gravity = {"samples": len(acc_static), "acc_median_g": acc.tolist(),
                   "gravity_roll_pitch_deg": [roll, pitch],
                   "result": "仅提供静置重力参考；需与机体水平基准一起判断，不自动写补偿"}
    return {"bag": str(Path(path).resolve()), "baseline": baseline, "axes": axes,
            "marker_body_correction_rpy_deg": list(marker_body_rpy_deg) if marker_body_rpy_deg is not None else None,
            "mocap_analysis_frame": "body after right-multiplied existing C" if marker_body_rpy_deg is not None else "raw marker",
            "baseline_source_diagnostics": source_diagnostics(
                o, a, g, acceleration, start+baseline_start,
                start+baseline_start+baseline_seconds, log_delay),
            "baseline_telemetry": telemetry_timing(
                log_timing, start+baseline_start, start+baseline_start+baseline_seconds),
            "gravity_reference": gravity,
            "supervisor_armed_observed": armed, "ground_check_valid": ground_valid,
            "overall_result": "地面传感器检查满足当前门限" if ground_valid else "不能整体验收：检查静置段、三轴正负转动和DISARM日志",
            "note": "仅诊断传感器零位/方向；门限是检查规则，不代表固件PID或带桨闭环已通过。"}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag")
    parser.add_argument("--baseline-seconds", type=float, default=8.0)
    parser.add_argument("--baseline-start", type=float, default=0.0, help="baseline start in seconds from bag start")
    parser.add_argument("--log-delay", type=float, default=.03, help="approximate onboard log transport delay, s")
    parser.add_argument("--output")
    parser.add_argument("--c-rpy",nargs=3,type=float,metavar=('ROLL','PITCH','YAW'),
                        help='Existing marker/body C in degrees; offline right multiplication only')
    args = parser.parse_args()
    if args.baseline_start < 0 or args.baseline_seconds <= 0:
        parser.error("baseline-start必须非负，baseline-seconds必须大于0")
    report = analyze(args.bag, args.baseline_seconds, args.log_delay, args.baseline_start,args.c_rpy)
    text = json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False)
    print(text)
    if args.output:
        Path(args.output).write_text(text+"\n")


if __name__ == "__main__":
    main()
