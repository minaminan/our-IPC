#!/bin/bash

# Start the tested Crazyswarm server only after both Nokov pose and brushless
# supervisor ARM have been confirmed by the user's existing cf_arm.py helper.
set -u

CRAZYSWARM_PATH="$(rospack find crazyswarm)" || exit 1
ARM_HELPER="$CRAZYSWARM_PATH/scripts/cf_arm.py"
PYTHON_BIN="${PYTHON_BIN:-python3}"
CF_URI="${CF_URI:-radio://0/80/2M/E7E7E7E702}"
NOKOV_SERVER_IP="${NOKOV_SERVER_IP:-10.1.1.198}"
NOKOV_RIGID_BODY="${NOKOV_RIGID_BODY:-cf2}"
SERVER_PID=""
ARM_ATTEMPTED=0

wait_for_server_exit() {
  local result=0
  while true; do
    wait "$SERVER_PID"
    result=$?
    kill -0 "$SERVER_PID" 2>/dev/null || return "$result"
    # Bash wait can be interrupted before the server handles SIGINT. Keep its
    # PID until actual exit/trace flush, then let the existing EXIT trap DISARM.
  done
}

forward_signal() {
  if [ -n "$SERVER_PID" ]; then
    kill -INT "$SERVER_PID" 2>/dev/null || true
  fi
}

cleanup() {
  if [ -n "$SERVER_PID" ] && kill -0 "$SERVER_PID" 2>/dev/null; then
    kill -INT "$SERVER_PID" 2>/dev/null || true
    wait_for_server_exit 2>/dev/null || true
  fi
  # The ARM packet may have reached the firmware even if the helper was
  # interrupted before it could confirm success. Always attempt DISARM after
  # any ARM attempt, not only after a confirmed return code.
  if [ "$ARM_ATTEMPTED" -eq 1 ]; then
    "$PYTHON_BIN" "$ARM_HELPER" --disarm --uri "$CF_URI" || true
    ARM_ATTEMPTED=0
  fi
}

trap forward_signal INT TERM
trap cleanup EXIT

if [ ! -f "$ARM_HELPER" ]; then
  echo "[ego_crazyswarm_bridge] 找不到 $ARM_HELPER" >&2
  exit 1
fi

ARM_ATTEMPTED=1
if ! "$PYTHON_BIN" "$ARM_HELPER" \
    --arm \
    --require-mocap \
    --uri "$CF_URI" \
    --server-ip "$NOKOV_SERVER_IP" \
    --rigid-body "$NOKOV_RIGID_BODY"; then
  echo "[ego_crazyswarm_bridge] Nokov/ARM 预检查失败，不启动 Crazyswarm" >&2
  exit 1
fi

"$@" &
SERVER_PID=$!
wait_for_server_exit
SERVER_RESULT=$?
SERVER_PID=""
trap - INT TERM

exit "$SERVER_RESULT"
