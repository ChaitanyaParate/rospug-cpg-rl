#!/usr/bin/env bash
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

unset VIRTUAL_ENV PYTHONHOME PYTHONPATH

set +u
source /opt/ros/jazzy/setup.bash
source /home/chaitanya/rospug_sim_deployment/install/setup.bash
set -u

exec /usr/bin/python3 "${SCRIPT_DIR}/teleop_hold.py" "$@"
