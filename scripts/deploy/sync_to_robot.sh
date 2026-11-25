#!/bin/bash
# scripts/deploy/sync_to_robot.sh
# ============================================================
# Bidirectional sync helper for the ROSpug physical robot.
#
# PUSH (default):  sync scripts + all 16 policies TO robot
# PULL:            rsync ALL robot data BACK to PC
#
# Usage:
#   bash scripts/deploy/sync_to_robot.sh          # push
#   bash scripts/deploy/sync_to_robot.sh pull     # pull data from robot
# ============================================================

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/../.." && pwd)"
cd "${REPO_ROOT}"

ROBOT_USER="hiwonder"
ROBOT_IP="192.168.149.1"
REMOTE_BASE="/home/hiwonder/pug"
LOCAL_RAW="data/from_robot_raw"

MODE="${1:-push}"

echo "================================================================="
echo "  ROSpug SSH Sync  [mode: ${MODE}]"
echo "  Robot: ${ROBOT_USER}@${ROBOT_IP}:${REMOTE_BASE}"
echo "================================================================="

# Connectivity check
ping -c 1 -W 2 "${ROBOT_IP}" > /dev/null 2>&1 || {
    echo "[WARNING] Cannot ping ${ROBOT_IP} — ensure Wi-Fi/Ethernet link is up."
}

if [ "${MODE}" = "pull" ]; then
    # ── PULL: robot data → PC ──────────────────────────────────
    echo "-> Pulling all data from robot to ${LOCAL_RAW}/ ..."
    mkdir -p "${LOCAL_RAW}"
    rsync -avz --progress \
        "${ROBOT_USER}@${ROBOT_IP}:${REMOTE_BASE}/data/" \
        "${LOCAL_RAW}/"
    echo ""
    echo "-> Organizing into DATA/05_step0_characterisation/ ..."
    python3 scripts/paper/organize_robot_data.py
    echo "================================================================="
    echo "  Pull + organize complete!"
    echo "================================================================="
else
    # ── PUSH: scripts + policies → robot ──────────────────────
    echo "-> Creating remote directories ..."
    ssh "${ROBOT_USER}@${ROBOT_IP}" \
        "mkdir -p ${REMOTE_BASE}/scripts \
                  ${REMOTE_BASE}/src/pug_bringup/scripts/exported \
                  ${REMOTE_BASE}/src/pug_bringup/scripts/exported_high_level_control \
                  ${REMOTE_BASE}/src/pug_bringup/config \
                  ${REMOTE_BASE}/src/pug_bringup/launch"

    echo "-> Syncing h1_optical_delay_test.py ..."
    scp scripts/benchmarks/h1_optical_delay_test.py \
        "${ROBOT_USER}@${ROBOT_IP}:${REMOTE_BASE}/scripts/"

    echo "-> Syncing pug_rl_node.py, visualize_gaits.py, pug_highlevel_controller.py, pug_wifi_bridge_robot.py & launch files ..."
    scp src/pug_bringup/scripts/pug_rl_node.py \
        "${ROBOT_USER}@${ROBOT_IP}:${REMOTE_BASE}/src/pug_bringup/scripts/"
    scp src/pug_bringup/scripts/visualize_gaits.py \
        "${ROBOT_USER}@${ROBOT_IP}:${REMOTE_BASE}/src/pug_bringup/scripts/"
    scp src/pug_bringup/scripts/pug_highlevel_controller.py \
        "${ROBOT_USER}@${ROBOT_IP}:${REMOTE_BASE}/src/pug_bringup/scripts/"
    scp src/pug_bringup/scripts/pug_wifi_bridge_robot.py \
        "${ROBOT_USER}@${ROBOT_IP}:${REMOTE_BASE}/src/pug_bringup/scripts/"
    scp src/pug_bringup/config/laser_filter_slam.yaml \
        "${ROBOT_USER}@${ROBOT_IP}:${REMOTE_BASE}/src/pug_bringup/config/"
    scp src/pug_bringup/launch/pug_rl_hw.launch \
        "${ROBOT_USER}@${ROBOT_IP}:${REMOTE_BASE}/src/pug_bringup/launch/"
    scp src/pug_bringup/launch/pug_highlevel_nav.launch \
        "${ROBOT_USER}@${ROBOT_IP}:${REMOTE_BASE}/src/pug_bringup/launch/"
    scp src/pug_bringup/launch/pug_hw_wifi_offload.launch \
        "${ROBOT_USER}@${ROBOT_IP}:${REMOTE_BASE}/src/pug_bringup/launch/"
    scp src/pug_bringup/CMakeLists.txt \
        "${ROBOT_USER}@${ROBOT_IP}:${REMOTE_BASE}/src/pug_bringup/"

    echo "-> Ensuring executable permissions on remote ROS nodes ..."
    ssh "${ROBOT_USER}@${ROBOT_IP}" \
        "chmod +x ${REMOTE_BASE}/src/pug_bringup/scripts/pug_rl_node.py \
                  ${REMOTE_BASE}/src/pug_bringup/scripts/visualize_gaits.py \
                  ${REMOTE_BASE}/src/pug_bringup/scripts/pug_highlevel_controller.py \
                  ${REMOTE_BASE}/src/pug_bringup/scripts/pug_wifi_bridge_robot.py"

    echo "-> Syncing exported low-level policies (Stage 1 CPG-RL) ..."
    rsync -avz src/pug_bringup/scripts/exported/ \
        "${ROBOT_USER}@${ROBOT_IP}:${REMOTE_BASE}/src/pug_bringup/scripts/exported/"

    echo "-> Syncing exported high-level navigation policies (Stage 2B RL) ..."
    rsync -avz src/pug_bringup/scripts/exported_high_level_control/ \
        "${ROBOT_USER}@${ROBOT_IP}:${REMOTE_BASE}/src/pug_bringup/scripts/exported_high_level_control/"

    echo "================================================================="
    echo "  Push complete!"
    echo "  To launch hierarchical autonomous navigation on robot:"
    echo "    ssh ${ROBOT_USER}@${ROBOT_IP}"
    echo "    roslaunch pug_bringup pug_highlevel_nav.launch mode:=neural"
    echo "  Or launch Wi-Fi offloaded SLAM/Navigation:"
    echo "    roslaunch pug_bringup pug_hw_wifi_offload.launch laptop_ip:=<LAPTOP_IP>"
    echo "================================================================="
fi
