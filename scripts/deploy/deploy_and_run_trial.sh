#!/bin/bash
# ==============================================================================
# scripts/deploy/deploy_and_run_trial.sh
# ==============================================================================
# Automates Phase 2 hardware trial deployment over SSH:
#   1. Sets the target ONNX policy (arm + seed) as active on the robot.
#   2. Verifies battery voltage before starting.
#   3. Launches pug_rl_node.py (runs for exactly 30.0s, safe neutral stop).
#   4. Automatically rsyncs the telemetry log back to the PC.
#
# Usage:
#   bash scripts/deploy/deploy_and_run_trial.sh <arm> <seed> [trial]
#
# Examples:
#   bash scripts/deploy/deploy_and_run_trial.sh arm1 101 1
#   bash scripts/deploy/deploy_and_run_trial.sh arm4 42 1
#   bash scripts/deploy/deploy_and_run_trial.sh arm3 101 2
# ==============================================================================

set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/../.." && pwd)"
cd "${REPO_ROOT}"

ROBOT_USER="hiwonder"
ROBOT_IP="192.168.149.1"
REMOTE_BASE="/home/hiwonder/pug"
REMOTE_EXPORT="${REMOTE_BASE}/src/pug_bringup/scripts/exported"

ARM="${1:-arm1}"
SEED="${2:-101}"
TRIAL="${3:-1}"
DURATION="${4:-20.0}"

# Normalize arm name
ARM=$(echo "$ARM" | tr '[:upper:]' '[:lower:]')

case "$ARM" in
    1|arm1)
        ARM_ID="arm1"
        POLICY_DIR="arm1_seed${SEED}"
        OBS_TYPE="nominal_1st_order"
        ;;
    3|arm3)
        ARM_ID="arm3"
        POLICY_DIR="arm3_seed${SEED}"
        OBS_TYPE="nominal_1st_order"
        ;;
    4|arm4)
        ARM_ID="arm4"
        POLICY_DIR="arm4_seed${SEED}"
        OBS_TYPE="calibrated_2nd_order"
        ;;
    5|arm5)
        ARM_ID="arm5"
        POLICY_DIR="arm5_seed${SEED}"
        OBS_TYPE="nominal_1st_order"
        ;;
    2|arm2)
        ARM_ID="arm2"
        POLICY_DIR="arm1_seed${SEED}"  # Arm 2 is the observer ablation of Arm 1
        OBS_TYPE="calibrated_2nd_order"
        ;;
    *)
        echo "❌ Unknown arm: $ARM. Choose arm1, arm3, arm4, arm5, or arm2."
        exit 1
        ;;
esac

echo "================================================================="
echo "  ROSpug Hardware Trial Dispatcher"
echo "================================================================="
echo "  Target Arm:       ${ARM_ID} (${POLICY_DIR})"
echo "  Target Seed:      ${SEED}"
echo "  Trial Number:     ${TRIAL}"
echo "  Observer Type:    ${OBS_TYPE}"
echo "  Duration:         ${DURATION}s ($(( $(echo "${DURATION} * 20" | bc | cut -d. -f1) )) steps @ 20 Hz - RSS 2027 3.0m Zone)"
echo "  Robot:            ${ROBOT_USER}@${ROBOT_IP}"
echo "================================================================="

# Connectivity check
if ! ping -c 1 -W 2 "${ROBOT_IP}" > /dev/null 2>&1; then
    echo "❌ Error: Cannot ping robot at ${ROBOT_IP}. Check connection!"
    exit 1
fi

echo "-> 1. Syncing latest node, launch & runner scripts to robot ..."
scp src/pug_bringup/scripts/pug_rl_node.py src/pug_bringup/scripts/visualize_gaits.py \
    "${ROBOT_USER}@${ROBOT_IP}:${REMOTE_BASE}/src/pug_bringup/scripts/"
scp src/pug_bringup/launch/pug_rl_hw.launch \
    "${ROBOT_USER}@${ROBOT_IP}:${REMOTE_BASE}/src/pug_bringup/launch/"
scp scripts/mitigation/run_trial_on_robot.sh \
    "${ROBOT_USER}@${ROBOT_IP}:${REMOTE_BASE}/scripts/"
ssh "${ROBOT_USER}@${ROBOT_IP}" "chmod +x ${REMOTE_BASE}/scripts/run_trial_on_robot.sh ${REMOTE_BASE}/src/pug_bringup/scripts/pug_rl_node.py ${REMOTE_BASE}/src/pug_bringup/scripts/visualize_gaits.py"

echo "-> 2. Activating policy on robot: ${POLICY_DIR} ..."
ssh "${ROBOT_USER}@${ROBOT_IP}" "
    if [ ! -d '${REMOTE_EXPORT}/policies/${POLICY_DIR}' ]; then
        echo '❌ Policy directory not found: ${REMOTE_EXPORT}/policies/${POLICY_DIR}'
        exit 1
    fi
    cp -v ${REMOTE_EXPORT}/policies/${POLICY_DIR}/policy.onnx* ${REMOTE_EXPORT}/
    mkdir -p /home/hiwonder/pug_rl_logs
"

echo "-> 3. Preparing trial execution on hardware ..."
echo "⚠️  SAFETY CHECKLIST:"
echo "   - Place robot on floor at tape marker #0"
echo "   - Align heading within ±5° of centerline"
echo "   - Clear 5-meter runway"
echo ""
read -p "Press [Enter] to LAUNCH ${DURATION}-second trial (or Ctrl+C to abort)..."

echo "-> 4. Launching ${DURATION}s trial on robot ..."
ssh -t "${ROBOT_USER}@${ROBOT_IP}" \
    "${REMOTE_BASE}/scripts/run_trial_on_robot.sh ${ARM_ID} ${SEED} ${TRIAL} ${OBS_TYPE} ${DURATION}"

echo "-> 5. Trial completed! Syncing logs from robot to PC ..."
mkdir -p data/from_robot_raw
rsync -avz --progress \
    "${ROBOT_USER}@${ROBOT_IP}:/home/hiwonder/pug_rl_logs/pug_rl_${ARM_ID}_seed_${SEED}_trial${TRIAL}_*.jsonl" \
    "data/from_robot_raw/" 2>/dev/null || \
rsync -avz --progress \
    "${ROBOT_USER}@${ROBOT_IP}:/home/hiwonder/pug_rl_logs/*.jsonl" \
    "data/from_robot_raw/"

echo "================================================================="
echo "✅ Trial complete and telemetry pulled to data/from_robot_raw/"
echo "================================================================="
