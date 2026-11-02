#!/bin/bash
# ==============================================================================
# scripts/run_trial_on_robot.sh
# ==============================================================================
# Executes directly on the ROSpug robot to safely launch a 30s hardware trial:
#   1. Cleanly stops any stale ROS nodes and clears /dev/rrc
#   2. Sources ROS Melodic and workspace environments
#   3. Launches pug_rl_hw.launch with specified parameters
# ==============================================================================

ARM_ID="${1:-arm1}"
SEED="${2:-101}"
TRIAL="${3:-1}"
OBS_TYPE="${4:-nominal_1st_order}"
DURATION="${5:-20.0}"

# 1. Cleanly stop any stale ROS processes or serial port locks
killall -9 rosmaster roslaunch roscore 2>/dev/null || true
pkill -9 -f '[p]ug_rl_node.py' 2>/dev/null || true
fuser -k /dev/rrc 2>/dev/null || true

# 2. Wait for ROS master port 11311 to clear
for i in 1 2 3 4 5; do
    if ! ss -tln | grep -q :11311; then break; fi
    sleep 0.5
done
sleep 0.5

# 3. Source ROS Melodic environment
source /opt/ros/melodic/setup.bash
source /home/hiwonder/pug/devel/setup.bash
source /home/hiwonder/third_party/ros_ws/devel/setup.bash 2>/dev/null || true

export ROS_MASTER_URI=http://localhost:11311
export ROS_IP=192.168.149.1

echo "================================================================="
echo "  [ROBOT] Launching ROSpug Trial"
echo "  Arm:           ${ARM_ID}"
echo "  Seed:          ${SEED}"
echo "  Trial:         ${TRIAL}"
echo "  Observer:      ${OBS_TYPE}"
echo "  Duration:      ${DURATION}s"
echo "================================================================="

exec roslaunch pug_bringup pug_rl_hw.launch \
    arm:="${ARM_ID}" \
    seed:="${SEED}" \
    trial:="${TRIAL}" \
    observer_type:="${OBS_TYPE}" \
    run_duration_s:="${DURATION}"
