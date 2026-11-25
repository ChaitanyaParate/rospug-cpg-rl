#!/usr/bin/env bash
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

# Avoid virtualenv Python shadowing ROS 2 Jazzy system Python packages
unset VIRTUAL_ENV PYTHONHOME PYTHONPATH

set +u
source /opt/ros/jazzy/setup.bash
source /home/chaitanya/rospug_sim_deployment/install/setup.bash
set -u

exec ros2 launch "${SCRIPT_DIR}/launch/hw_offload.launch.py" "$@"

