#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""单次 IPC 运行日志（CSV）汇总分析。

用法:
    python3 analyze_run.py <run_csv>            # 人类可读汇总
    python3 analyze_run.py <run_csv> --json     # JSON（供 aggregate.py / 批量脚本使用）

约定:
    - 日志列名可能带前导空格，读入后统一 strip
    - "导航段" 定义为 nav==1 的周期（旧日志无 nav 列时退化为 sfc_calls>0）
    - 所有时间列单位 ms;本脚本只做汇总,不做任何筛除
"""
import argparse
import json
import sys

import numpy as np
import pandas as pd

PCT = [0.5, 0.9, 0.95, 0.99]
TIME_COLS = ["mapping", "replan", "sfc", "mpc", "df", "cycle_total", "sfc_gen", "cache_check"]
EVENT_BITS = {
    "EV_NEW_GOAL": 1, "EV_REPLAN": 2, "EV_MPC_INFEASIBLE": 4, "EV_THRUST_SAT": 8,
    "EV_RATE_SAT": 16, "EV_TRACK_ERR": 32, "EV_OUT_SFC": 64, "EV_PROTECT": 128,
    "EV_TUBE_OVER": 256, "EV_RES_HIGH": 512,
}


def load(path):
    df = pd.read_csv(path)
    df.columns = [c.strip() for c in df.columns]
    return df


def summarize(path):
    df = load(path)
    if "nav" in df.columns:
        nav = df[df["nav"] == 1]
    else:  # 兼容旧日志
        nav = df[df["sfc_calls"] > 0]

    # ---- 航班窗口：从"新目标"事件到首次到达（dist_goal<0.3），仅取导航周期 ----
    ev_all = df["event"].fillna(0).astype(int) if "event" in df.columns else None
    goal_mask = (ev_all & 1) != 0 if ev_all is not None else None
    if goal_mask is not None and goal_mask.any():
        start = df[goal_mask].index[0]
        after = df.loc[start:]
        reached = after[after["dist_goal"] < 0.3]
        end = reached.index[0] if len(reached) else df.index[-1]
        flight = df.loc[start:end]
        if "nav" in df.columns:
            flight = flight[flight["nav"] == 1]
    else:
        flight = nav

    out = {
        "file": path,
        "rows": int(len(df)),
        "nav_rows": int(len(nav)),
        "nav_seconds": round(len(nav) / 100.0, 2),
        "flight_rows": int(len(flight)),
        "flight_seconds": round(len(flight) / 100.0, 2),
        "dist_goal_final": float(df["dist_goal"].iloc[-1]) if len(df) else None,
        "dist_goal_min": float(df["dist_goal"].min()) if len(df) else None,
        "sfc_total": int(df["sfc_total"].iloc[-1]) if "sfc_total" in df else None,
        "replan_total": int(df["replan_total"].iloc[-1]) if "replan_total" in df else None,
        "mpc_bad_total": int(df["mpc_bad_total"].iloc[-1]) if "mpc_bad_total" in df else None,
        "sat_total": int(df["sat_total"].iloc[-1]) if "sat_total" in df else None,
    }
    if len(flight) == 0:
        return out
    nav = flight  # 以下统计口径统一为航班窗口

    out["sfc_calls_dist"] = {str(k): int(v) for k, v in nav["sfc_calls"].value_counts().sort_index().items()}
    out["sfc_calls_per_cycle"] = round(float(nav["sfc_calls"].mean()), 3)
    out["deadline10_nav"] = round(float((nav["cycle_total"] > 10).mean()), 4) if "cycle_total" in nav else None

    stats = {}
    for c in TIME_COLS:
        if c not in nav.columns:
            continue
        s = nav[c]
        d = {"mean": round(float(s.mean()), 3), "max": round(float(s.max()), 3)}
        for p in PCT:
            d[f"p{int(p*100)}"] = round(float(s.quantile(p)), 3)
        stats[c] = d
    out["time_ms"] = stats

    if "event" in df.columns:
        ev = nav["event"].fillna(0).astype(int)
        out["events_nav"] = {k: int((ev & v != 0).sum()) for k, v in EVENT_BITS.items()}
        out["events_nav"]["EV_NONE"] = int((ev == 0).sum())

    if "rebuild" in nav.columns:
        out["rebuild_ratio_nav"] = round(float(nav["rebuild"].mean()), 4)
    if "invalid_reason" in nav.columns:
        out["invalid_reason_dist"] = {str(k): int(v) for k, v in nav["invalid_reason"].value_counts().sort_index().items()}
    if "min_obs" in nav.columns and (nav["min_obs"] >= 0).any():
        mo = nav.loc[nav["min_obs"] >= 0, "min_obs"]
        out["min_obs"] = {"min": round(float(mo.min()), 3), "p5": round(float(mo.quantile(0.05)), 3)}

    # 参考误差（若已记录 ref_*）：e_ref = 实际位置 - 最近路径点
    if {"px", "py", "pz", "ref_x", "ref_y", "ref_z"}.issubset(nav.columns):
        err = np.sqrt((nav["px"] - nav["ref_x"]) ** 2 + (nav["py"] - nav["ref_y"]) ** 2 + (nav["pz"] - nav["ref_z"]) ** 2)
        out["e_ref"] = {
            "mean": round(float(err.mean()), 4), "p95": round(float(err.quantile(0.95)), 4),
            "p99": round(float(err.quantile(0.99)), 4), "max": round(float(err.max()), 4),
        }
    return out


def print_human(r):
    print(f"文件: {r['file']}")
    print(f"总周期: {r['rows']} | 导航周期(含悬停): {r['nav_rows']} | "
          f"航班窗口: {r.get('flight_rows', 0)} (~{r.get('flight_seconds', 0)} s)")
    print(f"最终/最小 dist_goal: {r['dist_goal_final']:.3f} / {r['dist_goal_min']:.3f} m")
    print(f"sfc_total={r['sfc_total']} replan_total={r['replan_total']} "
          f"mpc_bad_total={r['mpc_bad_total']} sat_total={r['sat_total']}")
    if "sfc_calls_dist" in r:
        print(f"每导航周期 SFC 调用次数: 均值 {r['sfc_calls_per_cycle']}, 分布 {r['sfc_calls_dist']}")
        print(f"导航周期 deadline(10ms) miss 比例: {r['deadline10_nav']}")
        print("时间统计 (ms):")
        hdr = "  {:<12}{:>9}{:>9}{:>9}{:>9}{:>9}{:>9}".format("列", "mean", "p50", "p90", "p95", "p99", "max")
        print(hdr)
        for c, d in r["time_ms"].items():
            print("  {:<12}{:>9}{:>9}{:>9}{:>9}{:>9}{:>9}".format(
                c, d["mean"], d["p50"], d["p90"], d["p95"], d["p99"], d["max"]))
    if "events_nav" in r:
        evs = {k: v for k, v in r["events_nav"].items() if v}
        print(f"导航段事件计数: {evs}")
    if "e_ref" in r:
        print(f"e_ref (m): {r['e_ref']}")
    if "min_obs" in r:
        print(f"min_obs: {r['min_obs']}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("csv")
    ap.add_argument("--json", action="store_true")
    a = ap.parse_args()
    r = summarize(a.csv)
    if a.json:
        print(json.dumps(r, ensure_ascii=False, indent=1))
    else:
        print_human(r)


if __name__ == "__main__":
    main()
