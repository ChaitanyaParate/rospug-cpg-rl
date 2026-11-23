#!/bin/bash
# docker-entrypoint.sh — Sources ROS and workspace before any command
set -e

# Source ROS base
source /opt/ros/melodic/setup.bash

# Source the catkin workspace if it's been built
if [ -f /root/pug_ws/devel/setup.bash ]; then
    source /root/pug_ws/devel/setup.bash
fi

# Source RL virtual environment
if [ -f /opt/rl_venv/bin/activate ]; then
    source /opt/rl_venv/bin/activate
fi

exec "$@"
