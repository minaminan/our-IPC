#!/usr/bin/env bash
# Launch wrapper for the patched v27 crazyswarm_server + Nokov-only liblibmotioncapture.so.
# Called via roslaunch launch-prefix:
#   run_ctbr_server.sh <arm_on_start:true|false> <ignored_ros_executable> [ros args...]
set -euo pipefail

if [[ $# -lt 2 ]]; then
  echo "Usage: $0 <arm_on_start:true|false> <ignored_ros_executable> [args...]" >&2
  exit 2
fi

ARM_ON_START="$1"
shift 2  # drop arm_on_start and roslaunch's original crazyswarm_server executable path

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PKG_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"
BUILD_DIR="$SCRIPT_DIR/build"

SERVER_BIN="$BUILD_DIR/crazyswarm_server"
ADDON_LIB="$BUILD_DIR/libctbr_entry_transport.so"
MOCAP_LIB="$BUILD_DIR/liblibmotioncapture.so"

for f in "$SERVER_BIN" "$ADDON_LIB" "$MOCAP_LIB"; do
  if [[ ! -e "$f" ]]; then
    echo "ERROR: CTBR runtime artifact missing: $f" >&2
    echo "Build it first with:" >&2
    echo "  bash \$(rospack find our_ipc_cf2_support)/ctbr_runtime/build_ctbr_runtime.sh" >&2
    exit 2
  fi
done

export LD_LIBRARY_PATH="$BUILD_DIR${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"

if [[ -z "${CTBR_ENTRY_TRACE_FILE:-}" ]]; then
  TRACE_DIR="$HOME/.ros/our_ipc_logs/entry_traces"
  mkdir -p "$TRACE_DIR"
  export CTBR_ENTRY_TRACE_FILE="$TRACE_DIR/entry_trace_$(date +%Y%m%d_%H%M%S)_$$.csv"
else
  mkdir -p "$(dirname "$CTBR_ENTRY_TRACE_FILE")"
fi

if [[ "$ARM_ON_START" == "true" ]]; then
  exec bash "$PKG_DIR/scripts/cf_arm_mocap_wrapper.sh" "$SERVER_BIN" "$@"
fi

exec "$SERVER_BIN" "$@"
