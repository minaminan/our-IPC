#!/usr/bin/env bash
# Source all 5 ROS workspaces in the required order for our-IPC + CF2 real flight.
# IPC_ws/devel/setup.bash MUST be sourced last so quadrotor_msgs/PositionCommand MD5
# resolves to our-IPC's uav_sim/quadrotor_msgs.
#
# Usage:
#   source $(rospack find our_ipc_cf2_support)/scripts/env.sh
#   source /home/nan/planning/IPC_ws/src/our-IPC/our_ipc_cf2_support/scripts/env.sh

if [[ "${BASH_SOURCE[0]}" == "$0" ]]; then
  echo "Please source this script instead of executing it:" >&2
  echo "  source ${BASH_SOURCE[0]}" >&2
  exit 1
fi

for _ws_setup in \
  /opt/ros/noetic/setup.bash \
  /home/nan/planning/nokov_mocap_ws/devel/setup.bash \
  /home/nan/crazyswarm/ros_ws/devel/setup.bash \
  /home/nan/planning/ego-planner/devel/setup.bash \
  /home/nan/planning/IPC_ws/devel/setup.bash; do
  if [[ ! -r "$_ws_setup" ]]; then
    echo "ERROR: ROS setup file not found: $_ws_setup" >&2
    unset _ws_setup
    return 1
  fi
  if [[ "$_ws_setup" == "/opt/ros/noetic/setup.bash" ]]; then
    source "$_ws_setup" || { unset _ws_setup; return 1; }
  else
    source "$_ws_setup" --extend || { unset _ws_setup; return 1; }
  fi
done
unset _ws_setup

if command -v rospack >/dev/null 2>&1; then
  rospack find our_ipc >/dev/null || echo "WARN: our_ipc package not found" >&2
  rospack find our_ipc_cf2_support >/dev/null || echo "WARN: our_ipc_cf2_support package not found" >&2
fi
echo "our-IPC environment ready (IPC_ws sourced last). No nodes started, no ARM sent."
