#!/usr/bin/env bash
# 查出 Nokov 里"刚体名字 -> 资产 ID"，以及当前哪些刚体真的被跟踪。
#
# 什么时候用：
#   /mocap/odom 没有数据、或 /mocap_node/cf2/pose 的 position 是 9999.999 时，
#   **第一件事**就是确认 config/nokov_cf2_pose_only.yaml 里 rigid_bodies 的 key
#   （= Nokov 资产 ID）还是不是 cf2 的真实 ID。
#
# 为什么容易踩：
#   mocap_nokov 按**硬编码 ID** 匹配刚体，crazyswarm 按**名字**匹配。
#   刚体一旦删掉重建，Nokov 会重新分配 ID，于是 crazyswarm 照常工作、
#   只有 /mocap/odom 这条链路静默读错刚体（读不到就是 9999.999 哨兵值）。
#
# 用法：
#   bash nokov_id_probe.sh [动捕主机 IP，默认 10.1.1.198]
#
# 退出码：0 = 找到了被跟踪的刚体；2 = 一个都没被跟踪（场地没开/刚体不在视野）

set -uo pipefail

SERVER="${1:-10.1.1.198}"
WS="${NOKOV_WS:-$HOME/planning/nokov_mocap_ws}"
SRC="$WS/scripts/sdk_desc_probe.cpp"
INC="$WS/src/mocap_nokov/deps/nokov_sdk/include"
LIB="$WS/src/mocap_nokov/deps/nokov_sdk/lib/x64/libnokov_sdk.so"
BIN="${TMPDIR:-/tmp}/ipc_sdk_desc_probe"

for f in "$SRC" "$LIB"; do
    if [[ ! -e "$f" ]]; then
        echo "[ BAD ] 找不到 $f"
        echo "        用 NOKOV_WS=/path/to/nokov_mocap_ws 指定工作区路径"
        exit 1
    fi
done

# 源码比二进制新就重编
if [[ ! -x "$BIN" || "$SRC" -nt "$BIN" ]]; then
    echo "[ ..  ] 编译探针 ..."
    if ! g++ -I "$INC" -o "$BIN" "$SRC" "$LIB" -lpthread; then
        echo "[ BAD ] 编译失败"
        exit 1
    fi
fi

echo "[ ..  ] 连接动捕主机 $SERVER（最多等 30 s）..."
RAW="$(LD_LIBRARY_PATH="$(dirname "$LIB"):${LD_LIBRARY_PATH:-}" "$BIN" "$SERVER" 2>&1)"
echo "$RAW" | head -2 | sed 's/^/        /'

echo
echo "===== 1. 名字 -> 资产 ID（mocap_*_pose_only.yaml 的 key 要填这个）====="
if ! echo "$RAW" | grep -q "RigidBody desc:"; then
    echo "[ BAD ] 没有取到刚体清单。确认动捕软件在运行、主机 IP 正确。"
    exit 1
fi
echo "$RAW" | grep "RigidBody desc:" | sed -E "s/.*name='([^']*)' ID=([0-9-]+).*/    \1  ->  \2/" \
    | sed 's/^/  /'

echo
echo "===== 2. 当前真的被跟踪的刚体（第一帧）====="
TRACKED="$(echo "$RAW" | awk '/^frame=/{f++} f==1 && /^  \[/ && $0 !~ /9999999/' )"
if [[ -z "$TRACKED" ]]; then
    echo "[ BAD ] 这一帧所有刚体都是哨兵值 9999999 —— 场地里没有任何刚体被跟踪"
    exit 2
fi
echo "$TRACKED" | sed 's/^/  /'

echo
echo "===== 3. 结论 ====="
for want in cf2 cf1; do
    id="$(echo "$RAW" | grep "RigidBody desc:" \
          | sed -nE "s/.*name='${want}' ID=([0-9-]+).*/\1/p" | head -1)"
    [[ -z "$id" ]] && continue
    if echo "$TRACKED" | grep -q "ID=${id} "; then
        state="被跟踪 ✔"
    else
        state="未被跟踪（哨兵值）"
    fi
    printf '  %-5s ID=%-3s %s\n' "$want" "$id" "$state"
    if [[ "$want" == "cf2" ]]; then
        echo "        -> config/nokov_cf2_pose_only.yaml 的 rigid_bodies key 必须是 \"$id\""
    fi
done
echo
echo "提醒：Nokov 刚体删掉重建后 ID 会变（crazyswarm 按名字匹配所以不受影响，"
echo "      只有 /mocap/odom 这条链路会静默读错刚体）。每次重建刚体后都跑一次本脚本。"
