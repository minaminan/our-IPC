#!/usr/bin/env bash
# ============================================================
# demo_sim.sh —— our-IPC 一键仿真对照（成对运行 + 自动打印对比表）
#
# 用法:
#   bash demo_sim.sh <corridor|forest|forest_v1|avoid> [port]
# ============================================================
set -u
MODE=${1:-}
PORT=${2:-11390}
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PKG_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"
CFG="$PKG_DIR/config/maps"
RUN="$SCRIPT_DIR/run_sim_one.sh"
LOGDIR="${OUR_IPC_LOG_DIR:-$HOME/.ros/our_ipc_logs}"

G00=(IPC_USE_BODYRATE=false IPC_TRACKING_FEEDBACK=false IPC_TRACKING_PROTECTION=false
     IPC_TUBE=false IPC_TUBE_CONSERVATIVE=false IPC_HOVER_ESTI=false
     IPC_EXPAND_DYN=0.5 IPC_HOVER_THRUST=0.7)
G10=(IPC_USE_BODYRATE=false IPC_TRACKING_FEEDBACK=false IPC_TRACKING_PROTECTION=false
     IPC_TUBE=false IPC_TUBE_CONSERVATIVE=false IPC_HOVER_ESTI=false
     IPC_EXPAND_DYN=0.5 IPC_HOVER_THRUST=0.7)
G11V2=(IPC_USE_BODYRATE=true IPC_TRACKING_FEEDBACK=true IPC_TRACKING_PROTECTION=true
       IPC_TUBE=true IPC_RBODY=0.10 IPC_RDELAY=0.05 IPC_RTRACK=0.05 IPC_RTRACK_KV=0.10
       IPC_TUBE_CONSERVATIVE=false IPC_HOVER_ESTI=false
       IPC_EXPAND_DYN=0.5 IPC_HOVER_THRUST=0.7)
G11V1=(IPC_USE_BODYRATE=true IPC_TRACKING_FEEDBACK=true IPC_TRACKING_PROTECTION=true
       IPC_TUBE=true IPC_RBODY=0.15 IPC_RDELAY=0.15 IPC_RTRACK=0.05 IPC_RTRACK_KV=0.0
       IPC_TUBE_CONSERVATIVE=false IPC_HOVER_ESTI=false
       IPC_EXPAND_DYN=0.5 IPC_HOVER_THRUST=0.7)

case "$MODE" in
    corridor)
        A=demo_cor_g00; B=demo_cor_g10
        echo "== 走廊缓存对照：G00（缓存关） vs G10（缓存开）=="
        env "${G00[@]}" bash "$RUN" "$A" 15 0 1 corridor false 60 "$PORT"
        env "${G10[@]}" bash "$RUN" "$B" 15 0 1 corridor true  60 "$PORT"
        ;;
    forest)
        A=demo_for_g10; B=demo_for_g11v2
        echo "== 林地 seed609：G10 vs G11v2（全方法 v2 标准）=="
        env "${G10[@]}"   OUR_IPC_SCENE_CONFIG="$CFG/forest_sparse_seed609.yaml" bash "$RUN" "$A" 0 9 1 random true 60 "$PORT"
        env "${G11V2[@]}" OUR_IPC_SCENE_CONFIG="$CFG/forest_sparse_seed609.yaml" bash "$RUN" "$B" 0 9 1 random true 60 "$PORT"
        ;;
    forest_v1)
        A=demo_for_g11v1; B=demo_for_g11v2
        echo "== 林地 seed609：G11v1（r_tube=0.40 旧参数） vs G11v2（0.25+kv0.10）=="
        env "${G11V1[@]}" OUR_IPC_SCENE_CONFIG="$CFG/forest_sparse_seed609.yaml" bash "$RUN" "$A" 0 9 1 random true 60 "$PORT"
        env "${G11V2[@]}" OUR_IPC_SCENE_CONFIG="$CFG/forest_sparse_seed609.yaml" bash "$RUN" "$B" 0 9 1 random true 60 "$PORT"
        ;;
    avoid)
        A=demo_avoid_g00; B=demo_avoid_g11v2
        echo "== 突发障碍：G00 vs G11v2（自动目标 (10,0,1)）=="
        env "${G00[@]}"   bash "$RUN" "$A" 10 0 1 avoid false 60 "$PORT"
        env "${G11V2[@]}" bash "$RUN" "$B" 10 0 1 avoid true  60 "$PORT"
        ;;
    *)
        echo "用法: bash demo_sim.sh <corridor|forest|forest_v1|avoid> [port]"
        exit 2 ;;
esac

python3 - "$A" "$B" "$LOGDIR" <<'PY'
import glob, os, re, sys
import numpy as np, pandas as pd

A, B, logdir = sys.argv[1], sys.argv[2], sys.argv[3]

def sim_min_dis(tag):
    sp = f"/tmp/our_ipc_runs/{tag}/sim.log"
    if os.path.exists(sp):
        txt = open(sp, errors="ignore").read()
        m = re.search(r"minimum distance:\s*([\d.]+)", txt)
        if m:
            return float(m.group(1))
    return None

def stats(tag):
    fs = sorted(glob.glob(f"{logdir}/{tag}_*.csv"))
    if not fs:
        return None
    d = pd.read_csv(fs[-1]); d.columns = [c.strip() for c in d.columns]
    nav = d[d["nav"] == 1].reset_index(drop=True)
    if len(nav) == 0:
        return None
    ev = nav["event"].astype(int)
    gs = int(np.argmax((ev & 1) > 0)) if ((ev & 1) > 0).any() else 0
    ai = np.where((nav["dist_goal"] < 0.3).to_numpy())[0]
    ai = ai[ai >= gs]
    ae = int(ai[0]) + 1 if len(ai) else len(nav)
    seg = nav.iloc[gs:ae]
    e = np.sqrt((seg.px - seg.ref_x) ** 2 + (seg.py - seg.ref_y) ** 2 + (seg.pz - seg.ref_z) ** 2)
    mo = pd.to_numeric(seg["min_obs"], errors="coerce"); mo = mo[mo >= 0]
    evs = seg["event"].astype(int)
    md = sim_min_dis(tag)
    return {
        "到达": "是" if len(ai) else "超时",
        "航班时长 s": f"{len(seg)*0.01:.1f}",
        "复用率": f"{100*(1-seg['rebuild'].mean()):.1f}%",
        "SFC 均值 ms": f"{seg['sfc'].mean():.3f}",
        "e_ref P99 m": f"{e.quantile(0.99):.2f}",
        "e_ref 峰值 m": f"{e.max():.2f}",
        "min_obs 最低 m": f"{mo.min():.2f}" if len(mo) else "nan",
        "机-障最小距离 m": f"{md:.3f}" if md is not None else "-",
        "MPC 失败周期": str(int(((evs & 4) > 0).sum())),
        "出界周期": str(int(((evs & 64) > 0).sum())),
        "管超界周期": str(int(((evs & 256) > 0).sum())),
        "禁复用周期": str(int((seg["invalid_reason"].astype(int) == 6).sum())),
    }

sa, sb = stats(A), stats(B)
if sa is None or sb is None:
    print(f"[demo] 缺数据（A ok={sa is not None}, B ok={sb is not None}）")
    sys.exit(1)
print()
print(f"{'指标':<14} | {A:<20} | {B:<20}")
print("-" * 62)
for k in sa:
    print(f"{k:<14} | {sa[k]:<20} | {sb[k]:<20}")
print()
print(f"[demo] 日志: {logdir}/{A}_*.csv / {B}_*.csv")
PY
