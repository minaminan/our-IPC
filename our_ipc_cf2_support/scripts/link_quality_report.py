#!/usr/bin/env python3
"""飞行前链路体检：LQ 告警统计 + 遥测话题连续性（只读，不连飞机）。

两种数据源：
  1) 地面预检录的 bag（推荐）——同时给出 LQ 与各话题空窗；
  2) 已有的 roslaunch /rosout 日志——只给 LQ 统计，空窗无法计算。

LQ 口径（crazyswarm_server.cpp onLinkQuality）：
  每 100 个 radio 包统计一次 acked/sent，低于 0.7 打印
  "Link Quality low (0.xx)"。它是**无线层 ACK 比例**，不是 ROS 话题频率：
  ARC=3 会重传、SafeLink 会用收发计数去重/补包，所以个别包丢 ACK 时话题
  仍能维持 10/20 Hz。遥测连续性的硬门限仍是“空窗 ≤ 0.35 s”。

用法：
  rosrun our_ipc_cf2_support link_quality_report.py <bag>
  rosrun our_ipc_cf2_support link_quality_report.py --rosout latest
  rosrun our_ipc_cf2_support link_quality_report.py <bag> --window 0.35 --json

退出码：0=PASS，1=WARN，2=FAIL（可直接用于起飞前门禁）。
"""

import argparse
import collections
import json
import math
import os
import re
import sys
from pathlib import Path

DEFAULT_TOPICS = [
    "/cf2/hover",
    "/cf2/log1",
    "/cf2/rate_diag",
    "/cf2/attitude_diag",
    "/cf2/cmd_bodyrate",
    "/mocap/odom",
]

# 判定口径：空窗是硬门限；LQ 只看“告警频率”和“最低值”。
# 注意：服务端只在 <0.70 时打印，所以统计到的中位数是“告警窗有多深”，
# 不是整段链路的平均水平，不能拿来当判定门槛。
LQ_WARN_MIN = 0.55
LQ_FAIL_MIN = 0.45
LQ_WARN_RATE_PER_MIN = 5.0
LQ_FAIL_RATE_PER_MIN = 40.0

LQ_RE = re.compile(r"Link Quality low \(([0-9.]+)\)")
LAT_RE = re.compile(r"Latency too high!\s*Is\s*([0-9.]+)\s*s")


def _quantile(sorted_vals, q):
    if not sorted_vals:
        return None
    if len(sorted_vals) == 1:
        return sorted_vals[0]
    pos = q * (len(sorted_vals) - 1)
    lo = int(math.floor(pos))
    hi = min(lo + 1, len(sorted_vals) - 1)
    frac = pos - lo
    return sorted_vals[lo] * (1 - frac) + sorted_vals[hi] * frac


def scan_rosout(path):
    """从 rosout.log 或 bag 的 /rosout 消息序列里抽 LQ / Latency。"""
    lq = []          # (stamp, value)
    latency = []     # (stamp, value_s)
    for stamp, text in path:
        m = LQ_RE.search(text)
        if m:
            lq.append((stamp, float(m.group(1))))
            continue
        m = LAT_RE.search(text)
        if m:
            latency.append((stamp, float(m.group(1))))
    return lq, latency


def stats_from_rosout_log(log_path):
    lq, latency = scan_rosout(_iter_log_lines(log_path))
    return lq, latency


def _iter_log_lines(log_path):
    with open(log_path, "r", errors="replace") as f:
        for line in f:
            parts = line.split(None, 1)
            if len(parts) < 2:
                continue
            try:
                stamp = float(parts[0])
            except ValueError:
                continue
            yield stamp, parts[1]


def gap_stats(times, window):
    if len(times) < 3:
        return None
    times = sorted(times)
    diffs = [b - a for a, b in zip(times, times[1:])]
    diffs_sorted = sorted(diffs)
    med = diffs_sorted[len(diffs_sorted) // 2]
    return {
        "n": len(times),
        "median_hz": (1.0 / med) if med > 0 else float("inf"),
        "max_gap_s": max(diffs),
        "over_window": sum(1 for d in diffs if d > window),
        "over_0p2": sum(1 for d in diffs if d > 0.2),
    }


def summarize_lq(lq, span_s):
    values = sorted(v for _, v in lq)
    n = len(values)
    out = {
        "count": n,
        "per_min": (n / (span_s / 60.0)) if span_s > 0 else None,
        "median": _quantile(values, 0.5),
        "min": values[0] if values else None,
        "p10": _quantile(values, 0.10),
        "below_055": sum(1 for v in values if v < 0.55),
        "span_s": span_s,
    }
    return out


def verdict(lq_stat, gaps, window):
    reasons = []
    level = 0  # 0 pass, 1 warn, 2 fail

    worst = None
    for topic in ("/cf2/hover", "/cf2/log1", "/cf2/rate_diag", "/cf2/attitude_diag"):
        g = gaps.get(topic)
        if not g:
            continue
        if g["max_gap_s"] > window:
            level = 2
            reasons.append("%s 空窗 %.3f s > %.2f s" % (topic, g["max_gap_s"], window))
        if worst is None or g["max_gap_s"] > worst[1]:
            worst = (topic, g["max_gap_s"])

    med = lq_stat["median"]
    mn = lq_stat["min"]
    rate = lq_stat["per_min"] or 0.0
    if lq_stat["count"]:
        if (mn is not None and mn < LQ_FAIL_MIN) or rate > LQ_FAIL_RATE_PER_MIN:
            level = 2
            reasons.append("LQ 持续劣化：告警 %.1f 次/分、最低 %.2f" % (rate, mn))
        elif (mn is not None and mn < LQ_WARN_MIN) or rate > LQ_WARN_RATE_PER_MIN:
            level = max(level, 1)
            reasons.append("LQ 偶发低值：告警 %.1f 次/分、最低 %.2f（无线层噪声，非话题断流）"
                           % (rate, mn))
        if level == 0:
            reasons.append("LQ 告警 %.1f 次/分、告警窗最低 %.2f，均为可接受水平" % (rate, mn))
    else:
        reasons.append("无 LQ 告警")

    if not gaps:
        reasons.append("未提供 bag：空窗未检查（仅看 LQ，不能作为连续性结论）")

    if level == 0:
        reasons.insert(0, "LQ 与空窗均在门限内" if gaps else "LQ 正常（空窗未检查）")
    return level, reasons


def bag_report(bag_path, topics, window):
    import rosbag  # 延迟导入，--rosout 模式不需要

    times = collections.defaultdict(list)
    lq_raw = []
    latency_raw = []
    with rosbag.Bag(bag_path) as bag:
        info = bag.get_type_and_topic_info().topics
        available = [t for t in topics if t in info]
        missing = [t for t in topics if t not in info]
        scan_topics = ["/rosout"] + available
        for topic, msg, t in bag.read_messages(topics=scan_topics):
            if topic == "/rosout":
                text = msg.msg
                m = LQ_RE.search(text)
                if m:
                    lq_raw.append((t.to_sec(), float(m.group(1))))
                    continue
                m = LAT_RE.search(text)
                if m:
                    latency_raw.append((t.to_sec(), float(m.group(1))))
            else:
                times[topic].append(t.to_sec())
        span = bag.get_end_time() - bag.get_start_time()

    gaps = {tp: gap_stats(times[tp], window) for tp in available}
    lq_stat = summarize_lq(lq_raw, span)
    latency = {
        "count": len(latency_raw),
        "max_s": max((v for _, v in latency_raw), default=None),
    }
    return {
        "source": "bag",
        "path": str(bag_path),
        "span_s": span,
        "lq": lq_stat,
        "latency": latency,
        "gaps": gaps,
        "missing_topics": missing,
    }


def rosout_report(log_path, window):
    lq_raw, latency_raw = stats_from_rosout_log(log_path)
    stamps = [s for s, _ in lq_raw] + [s for s, _ in latency_raw]
    span = (max(stamps) - min(stamps)) if len(stamps) > 1 else 0.0
    return {
        "source": "rosout",
        "path": str(log_path),
        "span_s": span,
        "lq": summarize_lq(lq_raw, span),
        "latency": {
            "count": len(latency_raw),
            "max_s": max((v for _, v in latency_raw), default=None),
        },
        "gaps": {},
        "missing_topics": DEFAULT_TOPICS,
    }


def resolve_rosout(path_arg):
    if path_arg == "latest":
        p = Path.home() / ".ros" / "log" / "latest" / "rosout.log"
    else:
        p = Path(path_arg).expanduser()
    if not p.exists():
        raise SystemExit("[FAIL] 找不到 rosout 日志: %s" % p)
    return p


def _fmt(value, spec="%.2f"):
    return "n/a" if value is None else (spec % value)


def print_report(rep, window):
    level, reasons = verdict(rep["lq"], rep["gaps"], window)
    tag = ("PASS", "WARN", "FAIL")[level]
    print("=" * 74)
    print("链路体检  %s" % rep["path"])
    print("时长 %.1f s" % rep["span_s"])
    print("-" * 74)
    print("LQ 告警: %d 次 (%.1f 次/分)  告警窗中位 %s  最低 %s  p10 %s  <0.55 共 %d 个窗口"
          % (rep["lq"]["count"], rep["lq"]["per_min"] or 0.0,
             _fmt(rep["lq"]["median"]), _fmt(rep["lq"]["min"]),
             _fmt(rep["lq"]["p10"]), rep["lq"]["below_055"]))
    if rep["lq"]["count"]:
        print("  （中位/最低只统计被判 <0.70 的告警窗，描述“告警有多深”，不作为判定门槛）")
    print("Latency 告警: %d 次%s" % (
        rep["latency"]["count"],
        "" if rep["latency"]["max_s"] is None else "（最大 %.3f s）" % rep["latency"]["max_s"]))
    if rep["gaps"]:
        print("-" * 74)
        print("%-24s %6s %8s %10s %9s" % ("topic", "n", "中位Hz", "最大空窗", ">%.2fs" % window))
        for topic, g in rep["gaps"].items():
            print("%-24s %6d %8.1f %9.0fms %9d"
                  % (topic, g["n"], g["median_hz"], g["max_gap_s"] * 1000.0, g["over_window"]))
        if rep["missing_topics"]:
            print("（未录到: %s）" % ", ".join(rep["missing_topics"]))
    else:
        print("-" * 74)
        print("未提供 bag：空窗无法计算，仅能看 LQ。请用地面预检 bag 复核连续性。")
    print("-" * 74)
    print("判定: %s" % tag)
    for r in reasons:
        print("  - %s" % r)
    print("=" * 74)
    return level


def main():
    ap = argparse.ArgumentParser(description="飞行前链路体检（LQ + 空窗）")
    ap.add_argument("bag", nargs="?", help="地面预检 bag 路径")
    ap.add_argument("--rosout", help="只用 rosout 日志统计（可填 latest）")
    ap.add_argument("--window", type=float, default=0.35, help="空窗门限，默认 0.35 s")
    ap.add_argument("--topics", nargs="*", default=DEFAULT_TOPICS, help="要统计的话题")
    ap.add_argument("--json", metavar="PATH", help="把结果同时写到 json")
    args = ap.parse_args()

    if args.rosout and args.bag:
        ap.error("bag 与 --rosout 只能二选一")
    if not args.rosout and not args.bag:
        ap.error("需要 <bag> 或 --rosout latest")

    if args.rosout:
        rep = rosout_report(resolve_rosout(args.rosout), args.window)
    else:
        bag_path = Path(args.bag).expanduser()
        if not bag_path.exists():
            raise SystemExit("[FAIL] 找不到 bag: %s" % bag_path)
        rep = bag_report(bag_path, args.topics, args.window)

    level = print_report(rep, args.window)
    if args.json:
        rep["verdict"] = ("PASS", "WARN", "FAIL")[level]
        Path(args.json).expanduser().write_text(json.dumps(rep, indent=2, ensure_ascii=False))
        print("结果已写入 %s" % args.json)
    return level


if __name__ == "__main__":
    sys.exit(main())
