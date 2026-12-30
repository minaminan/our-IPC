#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Estimate a local hover input from repeated nonoverlapping high-level windows.

This is an operating-point estimate, not a maximum-thrust or full F(raw,V)
calibration. Only airborne IDLE windows before bodyrate takeover are accepted.
Bootstrap intervals describe repeatability within this bag, not systematic error.
"""
import argparse
import csv
import json
import math
from pathlib import Path

import numpy as np
import rosbag


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag")
    parser.add_argument("--output-dir", required=True)
    parser.add_argument("--window", type=float, default=5.0)
    parser.add_argument("--speed-limit", type=float, default=0.10)
    parser.add_argument("--vz-limit", type=float, default=0.05)
    parser.add_argument("--min-altitude", type=float, default=0.40)
    parser.add_argument("--position-span", type=float, default=0.10)
    parser.add_argument("--height-span", type=float, default=0.06)
    parser.add_argument("--yaw-span-deg", type=float, default=5.0)
    parser.add_argument("--voltage-span-mv", type=float, default=50.0)
    parser.add_argument("--voltage-band-mv", type=float, default=50.0,
                        help="fixed bands for comparing load-voltage conditions")
    parser.add_argument("--raw-max", type=float, default=60000.0)
    parser.add_argument("--exponent", type=float, default=2.0)
    args = parser.parse_args()
    if args.window < 2 or args.raw_max <= 0 or args.exponent <= 0 or args.voltage_band_mv <= 0:
        parser.error("window must be >=2 s; raw-max and exponent must be positive")

    odom, hover, states, actual = [], [], [], []
    with rosbag.Bag(args.bag) as bag:
        bag_start, bag_end = bag.get_start_time(), bag.get_end_time()
        for topic, msg, stamp in bag.read_messages(topics=[
                "/mocap/odom", "/cf2/hover", "/ego_crazyswarm_bridge/state", "/cf2/cmd_bodyrate"]):
            t = stamp.to_sec()
            if topic == "/mocap/odom":
                p, v, q = msg.pose.pose.position, msg.twist.twist.linear, msg.pose.pose.orientation
                yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
                tilt = math.acos(max(-1, min(1, 1-2*(q.x*q.x+q.y*q.y))))
                odom.append((t, p.x, p.y, p.z, v.x, v.y, v.z, yaw, tilt))
            elif topic == "/cf2/hover" and len(msg.values) == 7:
                hover.append((t, *msg.values))
            elif topic == "/ego_crazyswarm_bridge/state":
                states.append((t, msg.data))
            else:
                if topic == "/cf2/cmd_bodyrate":
                    actual.append(t)
    if not odom or not hover or not states:
        raise SystemExit("需要 /mocap/odom、7列 /cf2/hover 和 bridge state")
    o, h = np.array(odom), np.array(hover)
    o, h = o[o[:, 0].argsort()], h[h[:, 0].argsort()]
    states.sort()
    state_t = np.array([t for t, _ in states])
    state_names = np.array([s for _, s in states])
    end = min(bag_end, min(actual) if actual else bag_end)
    rows, rejections = [], {}

    def reject(reason):
        rejections[reason] = rejections.get(reason, 0) + 1

    # Grid is tied to bag start; every window is disjoint. Never cherry-pick
    # an interval by low/high thrust or reuse overlapping samples as repeats.
    for start in np.arange(bag_start, end - args.window + 1e-6, args.window):
        finish = start + args.window
        oo = o[(o[:, 0] >= start) & (o[:, 0] < finish)]
        hh = h[(h[:, 0] >= start) & (h[:, 0] < finish)]
        if len(oo) < 2 or len(hh) < 30:
            reject("insufficient_samples")
            continue
        if (oo[0, 0]-start > .15 or finish-oo[-1, 0] > .15
                or np.diff(oo[:, 0]).max() > .10
                or hh[0, 0]-start > .35 or finish-hh[-1, 0] > .35
                or np.diff(hh[:, 0]).max() > .35):
            reject("stream_gap")
            continue
        indices = np.searchsorted(state_t, np.r_[start, oo[:, 0], hh[:, 0]], side="right") - 1
        if np.any(indices < 0) or np.any(state_names[indices] != "IDLE"):
            reject("not_high_level_idle")
            continue
        if not np.isfinite(oo).all() or not np.isfinite(hh).all():
            reject("nonfinite")
            continue
        if (oo[:, 3].min() < args.min_altitude or hh[:, 1].min() <= 0
                or hh[:, 1].max() > args.raw_max):
            reject("ground_or_invalid_thrust")
            continue
        speed = np.linalg.norm(oo[:, 4:7], axis=1)
        if speed.max() > args.speed_limit or abs(oo[:, 6]).max() > args.vz_limit:
            reject("moving")
            continue
        if (np.linalg.norm(np.ptp(oo[:, 1:4], axis=0)) > args.position_span
                or np.ptp(oo[:, 3]) > args.height_span
                or np.rad2deg(oo[:, 8]).max() > 10
                or np.ptp(np.rad2deg(np.unwrap(oo[:, 7]))) > args.yaw_span_deg):
            reject("position_or_attitude_drift")
            continue
        if np.ptp(hh[:, 6]) > args.voltage_span_mv:
            reject("voltage_not_stable")
            continue
        raw = float(np.median(hh[:, 1]))
        rows.append({
            "start_s": float(start-bag_start), "end_s": float(finish-bag_start),
            "samples": len(hh), "raw_median": raw,
            "u_candidate": (raw / args.raw_max) ** args.exponent,
            "vbat_median_mv": float(np.median(hh[:, 6])),
            "raw_iqr": float(np.quantile(hh[:, 1], .75)-np.quantile(hh[:, 1], .25)),
            "height_span_m": float(np.ptp(oo[:, 3])),
            "max_speed_m_s": float(speed.max()),
        })

    output = Path(args.output_dir)
    output.mkdir(parents=True, exist_ok=True)
    report = {"bag": str(Path(args.bag).resolve()), "criteria": vars(args),
              "accepted_windows": rows, "rejected_windows": rejections,
              "note": "候选值仅适用本机体/电池条件；不是完整推力曲线，也不能证明bodyrate闭环稳定。"}
    voltage_groups = {}
    for row in rows:
        lower = math.floor(row["vbat_median_mv"] / args.voltage_band_mv) * args.voltage_band_mv
        voltage_groups.setdefault(lower, []).append(row)
    report["voltage_groups"] = []
    for lower, group in sorted(voltage_groups.items()):
        report["voltage_groups"].append({
            "voltage_band_mv": [lower, lower + args.voltage_band_mv],
            "windows": len(group),
            "descriptive_u_median": float(np.median([r["u_candidate"] for r in group])),
            "enough_windows_for_local_candidate": len(group) >= 3,
        })
    if len(rows) >= 3:
        candidates = np.array([r["u_candidate"] for r in rows])
        rng = np.random.default_rng(0)
        boot = np.median(rng.choice(candidates, size=(5000, len(candidates)), replace=True), axis=1)
        report.update({
            "u_median": float(np.median(candidates)),
            "window_u_min_max": [float(candidates.min()), float(candidates.max())],
            "within_bag_bootstrap_95_interval": [float(x) for x in np.quantile(boot, [.025, .975])],
            "voltage_window_medians_mv": [r["vbat_median_mv"] for r in rows],
            "interval_scope": "不重叠窗口重采样，仅表征本架次短期重复性；未覆盖秤/定位误差、窗口相关性、换电池和模型偏差。",
        })
    else:
        report["result"] = "不足3个合格窗口，不给出推荐初值；先查看拒绝原因，不要事后放宽判据凑样本。"
    path = output / (Path(args.bag).stem + "_calibration.json")
    path.write_text(json.dumps(report, indent=2, ensure_ascii=False) + "\n")
    if rows:
        with (output / (Path(args.bag).stem + "_windows.csv")).open("w", newline="") as stream:
            writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
            writer.writeheader()
            writer.writerows(rows)
    print("合格窗口: %d，每窗 %.1f s；拒绝原因: %s" % (len(rows), args.window, rejections))
    for row in rows:
        print("  %.1f～%.1f s: raw=%.1f u=%.5f V=%.3f height_span=%.3f m" %
              (row["start_s"], row["end_s"], row["raw_median"], row["u_candidate"],
               row["vbat_median_mv"]/1000, row["height_span_m"]))
    if "u_median" in report:
        print("窗口中位数 u=%.5f；窗口范围=%s" % (report["u_median"], report["window_u_min_max"]))
        print("本架次窗口 bootstrap 95%%区间: %s" % report["within_bag_bootstrap_95_interval"])
        print(report["interval_scope"])
    else:
        print(report["result"])
    print("按负载电压分组（每组>=3个窗口才足以形成局部候选）：")
    for group in report["voltage_groups"]:
        print("  %.0f～%.0f mV: %d窗, u中位数=%.5f, %s" % (
            *group["voltage_band_mv"], group["windows"], group["descriptive_u_median"],
            "窗口数达标；仍需独立架次验证" if group["enough_windows_for_local_candidate"] else "窗口不足"))
    if not any(g["enough_windows_for_local_candidate"] for g in report["voltage_groups"]):
        print("没有电压组达到3窗；全段统计不能直接作为下一架次的推荐初值。")
    print("结果已保存:", path)
    print(report["note"])


if __name__ == "__main__":
    main()
