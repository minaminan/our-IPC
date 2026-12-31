#!/usr/bin/env bash
# ============================================================
# run_sim_one.sh —— our-IPC 单次无头仿真自动化脚本
#
# 用法:
#   bash run_sim_one.sh <run_tag> [gx] [gy] [gz] [scene] [sfc] [timeout_s] [port]
#
#   scene: corridor | forest | random | avoid
#     - random 需要环境变量 OUR_IPC_SCENE_CONFIG=<yaml 绝对路径>
#     - avoid 自动发目标 (10, 0, 1)
#   输出:
#     /tmp/our_ipc_runs/<run_tag>/{roscore,ipc,sim}.log
#     ~/.ros/our_ipc_logs/<run_tag>_<timestamp>.csv
# ============================================================
set -u

RUN_TAG=${1:?usage: run_sim_one.sh <run_tag> [gx gy gz scene sfc timeout_s port]}
GX=${2:-15}; GY=${3:-0}; GZ=${4:-1}
SCENE=${5:-corridor}
SFC=${6:-true}
TIMEOUT=${7:-120}
PORT=${8:-11341}

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(cd "$SCRIPT_DIR/../.." && pwd)"
WS_DIR="$(cd "$REPO_DIR/../.." && pwd)"
LOGDIR="${OUR_IPC_LOG_DIR:-$HOME/.ros/our_ipc_logs}"
OUT="/tmp/our_ipc_runs/$RUN_TAG"
mkdir -p "$OUT" "$LOGDIR"

# shellcheck disable=SC1091
source /opt/ros/noetic/setup.bash
# shellcheck disable=SC1091
source "$WS_DIR/devel/setup.bash"
export ROS_MASTER_URI="http://localhost:$PORT"

IPC_LAUNCH="our_ipc our-ipc_headless.launch"
AUTO_GOAL=0
case "$SCENE" in
    forest)   SIM_LAUNCH="test_interface map_rc.launch" ;;
    corridor) SIM_LAUNCH="test_interface map_corridor.launch" ;;
    random)
        SCENE_CFG="${OUR_IPC_SCENE_CONFIG:-${IPC_SCENE_CONFIG:-}}"
        [ -z "$SCENE_CFG" ] && { echo "[run_sim_one] random 场景需要 OUR_IPC_SCENE_CONFIG=<yaml 绝对路径>"; exit 2; }
        SIM_LAUNCH="test_interface map_random.launch"
        ;;
    avoid)
        IPC_LAUNCH="our_ipc our-ipc_avoid.launch use_rviz:=false"
        SIM_LAUNCH="our_ipc fast_avoid.launch"
        AUTO_GOAL=1
        GX=10; GY=0; GZ=1
        ;;
    *) echo "[run_sim_one] 未知场景: $SCENE（可选 corridor|forest|random|avoid）"; exit 2 ;;
esac

for _ in $(seq 1 20); do
    ss -ltn 2>/dev/null | grep -q ":$PORT " || break
    sleep 0.5
done
if ss -ltn 2>/dev/null | grep -q ":$PORT "; then
    echo "[run_sim_one] 端口 $PORT 已被占用，请换端口"; exit 2
fi

SIM_EXTRA=""
MAP_SCENE=0
case "$SCENE" in forest|corridor|random) MAP_SCENE=1 ;; esac
if [ "$MAP_SCENE" = "1" ]; then
    USE_BR="${OUR_IPC_USE_BODYRATE:-${IPC_USE_BODYRATE:-true}}"
    SIM_EXTRA="use_bodyrate:=${USE_BR}"
    [ -n "${OUR_IPC_RATE_GAIN:-${IPC_RATE_GAIN:-}}" ] && SIM_EXTRA="$SIM_EXTRA rate_loop_gain:=${OUR_IPC_RATE_GAIN:-$IPC_RATE_GAIN}"
    [ -n "${OUR_IPC_HOVER_THRUST:-${IPC_HOVER_THRUST:-}}" ] && SIM_EXTRA="$SIM_EXTRA hover_thrust:=${OUR_IPC_HOVER_THRUST:-$IPC_HOVER_THRUST}"
    [ "$SCENE" = "random" ] && SIM_EXTRA="$SIM_EXTRA map_config:=${SCENE_CFG}"
fi
if [ "$SCENE" = "avoid" ]; then
    [ -n "${OUR_IPC_OBS_DIS:-${IPC_OBS_DIS:-}}" ] && SIM_EXTRA="$SIM_EXTRA obs_dis:=${OUR_IPC_OBS_DIS:-$IPC_OBS_DIS}"
    [ -n "${OUR_IPC_OBS_V:-${IPC_OBS_V:-}}" ]     && SIM_EXTRA="$SIM_EXTRA obs_v:=${OUR_IPC_OBS_V:-$IPC_OBS_V}"
    [ -n "${OUR_IPC_OBS_X:-${IPC_OBS_X:-}}" ]     && SIM_EXTRA="$SIM_EXTRA obs_x:=${OUR_IPC_OBS_X:-$IPC_OBS_X}"
fi

GIT_HASH=$(cd "$REPO_DIR" && git rev-parse --short HEAD 2>/dev/null || echo "unknown")
T0=$(date +%s)

SIM_PID=""; IPC_PID=""; ROSCORE_PID=""
cleanup() {
    for p in "$SIM_PID" "$IPC_PID" "$ROSCORE_PID"; do
        [ -n "$p" ] && kill -INT "$p" 2>/dev/null || true
    done
    sleep 1
    for p in "$SIM_PID" "$IPC_PID" "$ROSCORE_PID"; do
        [ -n "$p" ] && kill -KILL "$p" 2>/dev/null || true
    done
}
trap cleanup EXIT INT TERM

echo "[run_sim_one] $RUN_TAG | 场景=$SCENE 目标=($GX,$GY,$GZ) 缓存=$SFC 端口=$PORT"

roscore -p "$PORT" > "$OUT/roscore.log" 2>&1 &
ROSCORE_PID=$!
for _ in $(seq 1 100); do
    rosnode list >/dev/null 2>&1 && break
    sleep 0.2
done

EXTRA_ARGS="log_dir:=$LOGDIR"
[ -n "${IPC_TTL:-}" ]                 && EXTRA_ARGS="$EXTRA_ARGS sfc_cache_ttl:=${IPC_TTL}"
[ -n "${IPC_FORCE_PERIOD:-}" ]        && EXTRA_ARGS="$EXTRA_ARGS sfc_cache_force_period:=${IPC_FORCE_PERIOD}"
[ -n "${IPC_MARGIN:-}" ]              && EXTRA_ARGS="$EXTRA_ARGS sfc_cache_margin:=${IPC_MARGIN}"
[ -n "${IPC_SHRINK:-}" ]              && EXTRA_ARGS="$EXTRA_ARGS sfc_cache_shrink:=${IPC_SHRINK}"
[ -n "${IPC_MAP_CHECK:-}" ]           && EXTRA_ARGS="$EXTRA_ARGS sfc_cache_map_check:=${IPC_MAP_CHECK}"
[ -n "${IPC_INFLATE:-}" ]             && EXTRA_ARGS="$EXTRA_ARGS sfc_cache_inflate:=${IPC_INFLATE}"
[ -n "${IPC_REF_DIS:-}" ]             && EXTRA_ARGS="$EXTRA_ARGS ref_dis:=${IPC_REF_DIS}"
[ -n "${IPC_TRACKING_FEEDBACK:-}" ]   && EXTRA_ARGS="$EXTRA_ARGS tracking_feedback:=${IPC_TRACKING_FEEDBACK}"
[ -n "${IPC_TRACKING_PROTECTION:-}" ] && EXTRA_ARGS="$EXTRA_ARGS tracking_protection:=${IPC_TRACKING_PROTECTION}"
[ -n "${IPC_TRACKING_KR:-}" ]         && EXTRA_ARGS="$EXTRA_ARGS tracking_kR:=${IPC_TRACKING_KR}"
[ -n "${IPC_TRACKING_KYAW:-}" ]       && EXTRA_ARGS="$EXTRA_ARGS tracking_kYaw:=${IPC_TRACKING_KYAW}"
[ -n "${IPC_TUBE:-}" ]                && EXTRA_ARGS="$EXTRA_ARGS tube_enabled:=${IPC_TUBE}"
[ -n "${IPC_RBODY:-}" ]               && EXTRA_ARGS="$EXTRA_ARGS tube_r_body:=${IPC_RBODY}"
[ -n "${IPC_RTRACK:-}" ]              && EXTRA_ARGS="$EXTRA_ARGS tube_r_track:=${IPC_RTRACK}"
[ -n "${IPC_RTRACK_KV:-}" ]           && EXTRA_ARGS="$EXTRA_ARGS tube_r_track_kv:=${IPC_RTRACK_KV}"
[ -n "${IPC_RDELAY:-}" ]              && EXTRA_ARGS="$EXTRA_ARGS tube_r_delay:=${IPC_RDELAY}"
[ -n "${IPC_RMAP:-}" ]                && EXTRA_ARGS="$EXTRA_ARGS tube_r_map:=${IPC_RMAP}"
[ -n "${IPC_RLOC:-}" ]                && EXTRA_ARGS="$EXTRA_ARGS tube_r_loc:=${IPC_RLOC}"
[ -n "${IPC_TUBE_MONITOR:-}" ]        && EXTRA_ARGS="$EXTRA_ARGS tube_monitor:=${IPC_TUBE_MONITOR}"
[ -n "${IPC_TUBE_CONSERVATIVE:-}" ]   && EXTRA_ARGS="$EXTRA_ARGS tube_conservative:=${IPC_TUBE_CONSERVATIVE}"
[ -n "${IPC_HOVER_ESTI:-}" ]          && EXTRA_ARGS="$EXTRA_ARGS hover_esti:=${IPC_HOVER_ESTI}"
[ -n "${IPC_EXPAND_DYN:-}" ]          && EXTRA_ARGS="$EXTRA_ARGS astar_expand_dyn:=${IPC_EXPAND_DYN}"

# shellcheck disable=SC2086
roslaunch $IPC_LAUNCH run_tag:="$RUN_TAG" sfc_cache_enabled:="$SFC" $EXTRA_ARGS > "$OUT/ipc.log" 2>&1 &
IPC_PID=$!

# shellcheck disable=SC2086
roslaunch $SIM_LAUNCH $SIM_EXTRA > "$OUT/sim.log" 2>&1 &
SIM_PID=$!

READY=0
for _ in $(seq 1 150); do
    if timeout 2 rostopic echo -n1 /lidar_slam/odom >/dev/null 2>&1; then READY=1; break; fi
    sleep 0.2
done
if [ "$READY" != "1" ]; then
    echo "[run_sim_one] 等 odom 超时，中止。见 $OUT/*.log"; exit 3
fi

CSV=""
READY2=0
EMPTY_CNT=0
for _ in $(seq 1 150); do
    CSV=$(ls -t "$LOGDIR/${RUN_TAG}"_*.csv 2>/dev/null | head -1)
    if [ -n "$CSV" ]; then
        MO=$(tail -1 "$CSV" | awk -F',' '{gsub(/ /,"",$12); print $12}')
        if [ -n "$MO" ] && awk -v m="$MO" 'BEGIN{exit !(m>=0)}'; then READY2=1; break; fi
        if [ "$MO" = "-1" ] && [ "$(wc -l < "$CSV")" -ge 100 ]; then
            EMPTY_CNT=$((EMPTY_CNT+1))
            if [ "$EMPTY_CNT" -ge 75 ]; then READY2=1; break; fi
        fi
    fi
    sleep 0.2
done
if [ "$READY2" != "1" ]; then
    echo "[run_sim_one] 等点云就绪超时，中止。见 $OUT/*.log"; exit 3
fi

( rosparam dump "$OUT/params_dump.yaml" / ) >/dev/null 2>&1 || true

GO_OK=1
if [ "$AUTO_GOAL" = "1" ]; then
    GO_OK=0
    for _ in $(seq 1 150); do
        DG=$(tail -1 "$CSV" | awk -F',' '{gsub(/ /,"",$15); print $15}' 2>/dev/null)
        if [ -n "$DG" ] && awk -v d="$DG" 'BEGIN{exit !(d>8)}'; then GO_OK=1; break; fi
        sleep 0.2
    done
else
    rostopic pub -1 /goal geometry_msgs/PoseStamped \
        "{header: {frame_id: 'world'}, pose: {position: {x: $GX, y: $GY, z: $GZ}, orientation: {w: 1.0}}}" >/dev/null 2>&1 &
    PUB_PID=$!
    OK=0
    for _ in $(seq 1 50); do
        DG=$(tail -1 "$CSV" | awk -F',' '{gsub(/ /,"",$15); print $15}' 2>/dev/null)
        if [ -n "$DG" ] && awk -v d="$DG" 'BEGIN{exit !(d>8)}'; then OK=1; break; fi
        sleep 0.2
    done
    kill "$PUB_PID" 2>/dev/null || true; wait "$PUB_PID" 2>/dev/null || true
    [ "$OK" = "1" ] || GO_OK=0
fi

RESULT="timeout"
if [ "$GO_OK" != "1" ]; then
    RESULT="no_goal"
elif [ -n "$CSV" ]; then
    DEADLINE=$(( $(date +%s) + TIMEOUT ))
    HITS=0
    while [ "$(date +%s)" -lt "$DEADLINE" ]; do
        DG=$(tail -1 "$CSV" | awk -F',' '{gsub(/ /,"",$15); print $15}' 2>/dev/null)
        if [ -n "$DG" ] && awk -v d="$DG" 'BEGIN{exit !(d<0.3 && d>=0)}'; then
            HITS=$((HITS + 1))
            if [ "$HITS" -ge 2 ]; then RESULT="arrived"; break; fi
        else
            HITS=0
        fi
        sleep 0.3
    done
fi

DUR=$(( $(date +%s) - T0 ))
cleanup
trap - EXIT

echo "[run_sim_one] 完成: $RUN_TAG -> $RESULT (${DUR}s, git=$GIT_HASH)"
echo "[run_sim_one] CSV: ${CSV:-none}"
echo "[run_sim_one] 日志目录: $OUT"
