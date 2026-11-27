#!/usr/bin/env bash
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

CONFLICTS="$(pgrep -fa '(wifi_bridge_laptop\.py|async_slam_toolbox_node|nav2_amcl)' | grep -v -E "^($$|${PPID})[[:space:]]" || true)"
if [[ -n "${CONFLICTS}" ]]; then
  echo "[run_hw_offload] ERROR: Another ROSpug SLAM/localization stack is already running!" >&2
  echo "Running two sessions at once sends conflicting PCMD velocity streams and map->odom TFs," >&2
  echo "which causes violent on-the-spot jitter." >&2
  echo "" >&2
  echo "Conflicting processes:" >&2
  echo "${CONFLICTS}" >&2
  echo "" >&2
  echo "Stop the previous terminal with Ctrl+C, or run:" >&2
  echo '  pkill -f "wifi_bridge_laptop|slam_toolbox|nav2_amcl|map_server|navigation_node"' >&2
  exit 1
fi

# Avoid virtualenv Python shadowing ROS 2 Jazzy system Python packages
unset VIRTUAL_ENV PYTHONHOME PYTHONPATH

set +u
source /opt/ros/jazzy/setup.bash
source /home/chaitanya/rospug_sim_deployment/install/setup.bash
set -u

exec ros2 launch "${SCRIPT_DIR}/launch/hw_offload.launch.py" "$@"

