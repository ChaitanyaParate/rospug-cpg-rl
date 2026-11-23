# ROSpug RL — Command Reference

> Quick-access cheatsheet for every command used in this project.  
> Dev machine: Acer Predator (GTX 1650 Ti, CUDA 12.6)  
> Hardware: Hiwonder ROSpug, Jetson Nano, Ubuntu 18.04, ROS Melodic

---

## 1. Docker — Build & Start

```bash
# Allow Docker to use the host X11 display (for MuJoCo live viewer)
xhost +local:docker

# Build training image (first time: ~15 min, ~5 GB download)
docker compose build rospug_train

# Build deployment/Gazebo image
docker compose build rospug_deploy

# ── Interactive Sessions ──────────────────────────────────────────────

# Start a shell in the training container
docker compose run --rm -w /root/pug_ws rospug_train bash

# Start a shell in the deploy/Gazebo container
docker compose run --rm rospug_deploy bash

# ── Inside the deploy container — build catkin workspace ─────────────
catkin_make -DCATKIN_BLACKLIST_PACKAGES="pug_peripherals"
source devel/setup.bash
```

---

## 2. Training — MLP Policy (PPO)

```bash
# Train from scratch
docker compose run --rm -w /root/pug_ws rospug_train \
    python3 pug_rl/train_ppo.py \
    --run-name my_run \
    --timesteps 1000000

# Resume from checkpoint
docker compose run --rm -w /root/pug_ws rospug_train \
    python3 pug_rl/train_ppo.py \
    --resume pug_rl/runs/mixed_phase8_gentle_highspeed/best_model \
    --timesteps 1000000 \
    --run-name mixed_phase9 \
    --lr 1e-5

# TensorBoard (accessible at http://localhost:6006)
docker compose run --rm -w /root/pug_ws -p 6006:6006 rospug_train \
    tensorboard --logdir pug_rl/runs --host 0.0.0.0 --port 6006
```

---

## 3. Training — LSTM Policy (RecurrentPPO)

```bash
# Train LSTM from scratch (3M steps recommended)
docker compose run --rm -w /root/pug_ws rospug_train \
    python3 pug_rl/train_lstm.py \
    --run-name lstm_phase1_foundation \
    --timesteps 3000000 \
    --lr 2e-4

# Resume LSTM from checkpoint
docker compose run --rm -w /root/pug_ws rospug_train \
    python3 pug_rl/train_lstm.py \
    --resume pug_rl/runs/lstm_phase1_foundation/best_model \
    --timesteps 2500000 \
    --run-name lstm_phase2 \
    --lr 5e-5
```

**LSTM flags:** Always add `--recurrent` to eval/deploy commands for LSTM models.

---

## 4. Evaluation & Visualisation

```bash
# ── MLP Policy ───────────────────────────────────────────────────────
# Basic eval (random velocity command)
docker compose run --rm -w /root/pug_ws rospug_train \
    python3 pug_rl/eval_policy.py \
    --run pug_rl/runs/mixed_phase8_gentle_highspeed \
    --episodes 3 --vx 0.3

# Fixed command, save video
docker compose run --rm -w /root/pug_ws rospug_train \
    python3 pug_rl/eval_policy.py \
    --run pug_rl/runs/mixed_phase8_gentle_highspeed \
    --episodes 1 --vx 0.3 --vy 0.0 --yaw 0.0 --video

# Live 3D viewer (requires xhost +local:docker first)
docker compose run --rm -w /root/pug_ws rospug_train \
    python3 pug_rl/eval_policy.py \
    --run pug_rl/runs/mixed_phase8_gentle_highspeed \
    --episodes 1 --vx 0.3 --live

# ── LSTM Policy (add --recurrent) ────────────────────────────────────
docker compose run --rm -w /root/pug_ws rospug_train \
    python3 pug_rl/eval_policy.py \
    --run pug_rl/runs/lstm_phase1_foundation \
    --episodes 3 --vx 0.3 --recurrent

# Evaluate Kaggle checkpoint
docker compose run --rm -w /root/pug_ws rospug_train \
    python3 pug_rl/eval_policy.py \
    --run kaggle_training_setup/pug_rl/runs/lstm_phase2_foundation \
    --episodes 1 --vx 0.3 --recurrent --video
```

> **Note:** `--run` takes the folder path, NOT the `.zip` file directly.  
> Video is saved to `pug_rl/runs/<run_name>_ep1.mp4`.

---

## 5. CPG Gait Visualiser

```bash
# Headless (no display required) — trot gait
docker compose run --rm -w /root/pug_ws rospug_train \
    python3 src/pug_bringup/scripts/visualize_gaits.py --gait trot

# With turning
docker compose run --rm -w /root/pug_ws rospug_train \
    python3 src/pug_bringup/scripts/visualize_gaits.py \
    --gait trot --turn-strategy tank --turn-rate 1.0

# All gaits
docker compose run --rm -w /root/pug_ws rospug_train \
    python3 src/pug_bringup/scripts/visualize_gaits.py --gait all
```

Available `--gait`: `trot`, `amble`, `walk`, `all`  
Available `--turn-strategy`: `none`, `aa`, `asl`, `tank`  
`--turn-rate`: `-1.0` (right) → `0.0` (straight) → `+1.0` (left)

---

## 6. SYNLOCO-VE (Velocity Estimator)

```bash
# Step 1 — Collect proprioception dataset (500k steps, ~34 min)
docker compose run --rm -w /root/pug_ws rospug_train \
    python3 pug_rl/collect_ve_data.py \
    --run pug_rl/runs/mixed_phase5_cpg_v2 \
    --steps 500000

# Step 2 — Train velocity estimator (200 epochs, ~3-4 hours)
docker compose run --rm -w /root/pug_ws rospug_train \
    python3 pug_rl/train_ve.py \
    --epochs 200 \
    --lr 1e-3 \
    --out pug_rl/runs/ve_estimator
```

VE checkpoint: `pug_rl/runs/ve_estimator/ve_best_scripted.pt` (TorchScript, ready for ROS deployment)

---

## 7. Kaggle Training Setup

```bash
# Package for Kaggle upload (run from workspace root)
cd kaggle_training_setup
rm rospug_kaggle.zip
zip -r rospug_kaggle.zip pug_rl/

# After modifying pug_env.py or train_lstm.py, sync to kaggle dir first:
cp pug_rl/pug_env.py pug_rl/train_lstm.py src/pug_bringup/scripts/visualize_gaits.py \
   kaggle_training_setup/pug_rl/
```

**Kaggle notebook setup cell:**
```python
!pip uninstall -y gym
!pip install --upgrade stable-baselines3 sb3-contrib gymnasium shimmy
```

---

## 8. Physical Hardware Deployment (Jetson Nano)

### SSH into robot
```bash
# Connect to robot WiFi: SSID "HW*", password: hiwonder
ssh hiwonder@<robot-ip>
```

### One-time setup (Jetson Nano)
```bash
# Install Python dependencies
~/rl_venv/bin/pip install --trusted-host pypi.org --trusted-host pypi.python.org \
    --trusted-host files.pythonhosted.org \
    netifaces numpy scipy stable-baselines3 sb3-contrib
```

### Every hardware run
```bash
# 1. Stop background service (locks the serial port otherwise)
sudo systemctl stop pug_bringup.service
sudo systemctl disable pug_bringup.service

# 2. Kill any stale ROS processes
sudo killall -9 rosmaster roslaunch python python3

# 3. Start ROS master (in terminal 1)
roscore

# 4. Start hardware drivers: servos + IMU (in terminal 2)
roslaunch pug_bringup driver.launch

# 5. Run the RL policy — hardware mode, 50 Hz (in terminal 3)
cd ~/pug/src/pug_bringup/scripts
~/rl_venv/bin/python pug_rl_node.py \
    _model_path:=best_model.zip \
    _recurrent:=true \
    _ctrl_hz:=50

# ── Mode toggle ───────────────────────────────────────────────────────
# Gazebo simulation mode:
~/rl_venv/bin/python pug_rl_node.py \
    _model_path:=best_model.zip \
    _recurrent:=true \
    _sim:=true

# With velocity estimator (VE) enabled:
~/rl_venv/bin/python pug_rl_node.py \
    _model_path:=best_model.zip \
    _recurrent:=true \
    _ve_model_path:=/home/hiwonder/pug/pug_rl/runs/ve_estimator/ve_best_scripted.pt

# View live telemetry logs
ls ~/pug_rl_logs/*.jsonl
tail -f ~/pug_rl_logs/<latest>.jsonl
```

### Single launch (everything at once — requires `pug_rl_hw.launch`)
```bash
roslaunch pug_bringup pug_rl_hw.launch \
    model_path:=/home/hiwonder/pug/pug_rl/runs/lstm_phase2_foundation/best_model.zip
```

---

## 9. Sim-to-Real Tuning (no retraining needed)

Edit these constants at the top of `pug_rl_node.py` on the Jetson to correct leg offset:

```python
# Positive = swing leg FORWARD, Negative = swing leg BACKWARD
HW_THIGH_OFFSET_FRONT = -0.25   # (tested: negative sign shifts front legs forward)
HW_THIGH_OFFSET_BACK  =  0.00
HW_CALF_OFFSET_FRONT  =  0.00
HW_CALF_OFFSET_BACK   =  0.00
```

---

## 10. Git

```bash
# Check status
git status

# Stage all project files (src/ is gitignored — edit on Jetson directly)
git add README.md pug_rl/README.md src/pug_bringup/scripts/visualize_gaits.py \
        pug_rl/pug_env.py pug_rl/train_lstm.py pug_rl/train_ppo.py \
        hardware_run_log/

# Commit
git commit -m "feat: <description>"

# Push
git push origin main
```

---

## 11. Docker Housekeeping

```bash
# Check disk usage (Docker images can get large)
df -h
docker system df

# Remove dangling images/containers (safe)
docker system prune -f

# Full clean — removes ALL unused images (use with care)
docker system prune -af
```

---

## 12. Useful ROS Commands (Jetson Nano)

```bash
# Monitor IMU raw topic
rostopic echo /ros_robot_controller/imu_raw

# Monitor filtered IMU
rostopic echo /imu/data

# Check topic publish rates
rostopic hz /ros_robot_controller/imu_raw
rostopic hz /imu/data

# Check all active topics
rostopic list

# Monitor joint states (Gazebo only)
rostopic echo /pug/joint_states
```

---

## 13. Quick Model Reference

| Model | Path | Notes |
|-------|------|-------|
| **MLP best** | `pug_rl/runs/mixed_phase8_gentle_highspeed/best_model.zip` | 0.40 m/s cap, 100 Hz |
| **LSTM Phase 1** | `pug_rl/runs/lstm_phase1_foundation/best_model.zip` | 500k steps, 50 Hz |
| **LSTM Phase 2 (Kaggle)** | `kaggle_training_setup/pug_rl/runs/lstm_phase2_foundation/best_model.zip` | 3.3M steps, 50 Hz, **CURRENT BEST** ← deploy this |
| **VE (TorchScript)** | `pug_rl/runs/ve_estimator/ve_best_scripted.pt` | Velocity estimator for ROS |

> **Speed limits:** `CMD_VX` max = **0.40 m/s** (5.5 Hz actuator bandwidth limit, measured on hardware).
