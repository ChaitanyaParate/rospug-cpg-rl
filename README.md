# ROSPug RL

Reinforcement learning locomotion pipeline for the **Hiwonder ROSpug** 12-DOF quadruped robot.

Trains a residual PPO policy on top of a Hopf-oscillator CPG prior in MuJoCo, then transfers to hardware.  
The policy uses a **9-dim action space** that continuously blends Trot and Walk gaits via a learned mixing weight α.

Two policy architectures are supported:
- **MLP (feedforward)** — `train_ppo.py` — fast to train, robust to latency variance, current deployment baseline.
- **LSTM (memory-enabled)** — `train_lstm.py` — matches the Visual CPG-RL paper's `LSTM(512)→FC(256)→FC(128)` brain; better energy efficiency and velocity tracking at the cost of stricter latency calibration.

---

## Architecture

![Coupled Hopf CPG Equation](pug_rl/12-Oscillator_Coupled_Hopf_CPG_Network.png)

Two separate Docker containers keep the RL training stack and the ROS deployment stack independent:

| Container | Image | Base | Purpose |
|---|---|---|---|
| `rospug_train` | `rospug-train:latest` | Ubuntu 24.04 + CUDA 12.6 | PPO training, MuJoCo simulation, TensorBoard |
| `rospug_deploy` | `rospug-deploy:latest` | Ubuntu 18.04 + ROS Melodic | ROS middleware, Gazebo, Jetson deployment |

---

## Quick Start — Training Container

```bash
# Build the training image (first time: ~15 min, downloads ~5 GB of CUDA layers)
docker compose build rospug_train

# Start an interactive session
docker compose run --rm -w /root/pug_ws rospug_train bash

# Inside the container — headless MuJoCo gait visualiser
cd ~/pug_ws
python3 pug_rl/visualize_gaits.py --gait trot

# Or with turning
python3 pug_rl/visualize_gaits.py --gait trot --turn-strategy tank --turn-rate 1.0

# ── MLP Policy (fast, latency-robust) ─────────────────────
# Train from scratch
python3 pug_rl/train_ppo.py --run-name my_run --timesteps 1000000

# Resume MLP from checkpoint
python3 pug_rl/train_ppo.py \
    --resume pug_rl/runs/mixed_phase8_gentle_highspeed/best_model \
    --timesteps 1000000 \
    --run-name mixed_phase9 \
    --lr 1e-5

# ── LSTM Policy (memory-enabled, energy-efficient) ──────────
# Train LSTM from scratch (3M steps recommended)
python3 pug_rl/train_lstm.py \
    --run-name lstm_phase1_foundation \
    --timesteps 3000000 \
    --lr 2e-4

# Resume LSTM from checkpoint
python3 pug_rl/train_lstm.py \
    --resume pug_rl/runs/lstm_phase1_foundation/best_model \
    --timesteps 2500000 \
    --run-name lstm_phase2 \
    --lr 5e-5

# ── Evaluate ────────────────────────────────────────────────
# Evaluate MLP policy
python3 pug_rl/eval_policy.py \
    --run pug_rl/runs/mixed_phase8_gentle_highspeed \
    --episodes 3 --vx 0.3 --vy 0.0 --yaw 0.0

# Evaluate LSTM policy (--recurrent flag required)
python3 pug_rl/eval_policy.py \
    --run pug_rl/runs/lstm_phase1_foundation \
    --episodes 3 --vx 0.3 --vy 0.0 --yaw 0.0 --recurrent

# Live 3D viewer with LSTM
python3 pug_rl/eval_policy.py \
    --run pug_rl/runs/lstm_phase1_foundation \
    --episodes 1 --vx 0.3 --recurrent --live

# Launch TensorBoard (accessible at http://localhost:6006)
tensorboard --logdir pug_rl/runs --host 0.0.0.0 --port 6006
```

**Command velocity limits** (Phase 8 / LSTM Phase 1 — hardware-capped):

| Parameter | Min | Max | Note |
|---|---|---|---|
| `--vx` (forward) | −0.1 m/s | **+0.40 m/s** | Capped to 5.5 Hz servo bandwidth limit |
| `--vy` (lateral) | −0.1 m/s | +0.1 m/s | |
| `--yaw` (turn rate) | −0.4 rad/s | +0.4 rad/s | |

> **Note:** `eval_policy.py` uses `--run <run_dir>` (the folder) and automatically loads
> `best_model.zip` and `vecnormalize.pkl` from that directory. Do **not** append `.zip` to the path.  
> Add `--recurrent` when evaluating any LSTM (`train_lstm.py`) checkpoint — omitting it will silently ignore the LSTM hidden state and produce garbage actions.

Available `--gait` options: `trot`, `amble`, `walk`, `all`  
Available `--turn-strategy` options: `none`, `aa`, `asl`, `tank`  
`--turn-rate`: `-1.0` (right) → `0.0` (straight) → `+1.0` (left)

---

## Quick Start — Deployment / ROS Container (Gazebo Simulation)

```bash
# Allow Docker to use the host X11 display (for Gazebo GUI)
xhost +local:docker

# Build and start the ROS container
docker compose build rospug_deploy
docker compose run --rm rospug_deploy bash

# Inside the container — build the catkin workspace
cd ~/pug_ws
catkin_make -DCATKIN_BLACKLIST_PACKAGES="pug_peripherals"
source devel/setup.bash

# Run the RL policy in Gazebo simulation
~/rl_venv/bin/python src/pug_bringup/scripts/pug_rl_node.py \
    _model_path:=best_model.zip _recurrent:=true _sim:=true
```

---

## Quick Start — Isaac Sim Export

If you intend to train or deploy in NVIDIA Isaac Sim, a standalone, physics-calibrated URDF is required. We provide a zero-dependency Python script to convert the ROS Xacro files into an Isaac Sim-ready asset folder.

```bash
# Generate the Isaac Sim assets (no ROS installation required)
python3 scripts/xacro_to_urdf.py --output isaac_sim_assets/pug.urdf --strip-gazebo

# Copy the meshes into the asset folder
mkdir -p isaac_sim_assets/meshes
cp -r src/pug_description/meshes/* isaac_sim_assets/meshes/
```

**Import Notes:**
- Import `isaac_sim_assets/pug.urdf` via File → Import → URDF.
- Uncheck **Fix Base Link** (the quadruped must be free-floating).
- Set joint drive type to **Position**.
- The script automatically injects the correct ground-truth physics (1.65 kg base mass, 2.94 Nm stall torque, 0.8 damping) based on `hw_characterisation.json`. However, you must manually set the **Actuator low-pass filter (τ = 0.029 s)** in the USD properties after import.

---

## Quick Start — Physical Hardware Deployment (Jetson Nano)

Connect to the robot over WiFi (`HW*`, pw: `hiwonder`) and SSH in.

```bash
# ── On the Jetson Nano ─────────────────────────────────────────

# 1. Install Python 3.8 venv dependencies (one-time setup, may need --trusted-host flags on campus network)
~/rl_venv/bin/pip install --trusted-host pypi.org --trusted-host pypi.python.org \
    --trusted-host files.pythonhosted.org netifaces numpy scipy stable-baselines3 sb3-contrib

# 2. Stop the background auto-start service (locks the serial port otherwise)
sudo systemctl stop pug_bringup.service
sudo systemctl disable pug_bringup.service    # prevent it restarting on reboot

# 3. Kill any stale ROS processes
sudo killall -9 rosmaster roslaunch python python3

# 4. Start ROS master (in a separate terminal or screen session)
roscore &

# 5. Start the minimal hardware drivers (servos + IMU filter only — no camera, lidar)
roslaunch pug_bringup driver.launch

# 6. In a new terminal — run the RL node
cd ~/pug/src/pug_bringup/scripts
~/rl_venv/bin/python pug_rl_node.py \
    _model_path:=best_model.zip \
    _recurrent:=true \
    _ctrl_hz:=50

# ── To switch between hardware and Gazebo: ─────────────────────
# Hardware mode (default, _sim omitted or false):
~/rl_venv/bin/python pug_rl_node.py _model_path:=best_model.zip _recurrent:=true

# Gazebo simulation mode:
~/rl_venv/bin/python pug_rl_node.py _model_path:=best_model.zip _recurrent:=true _sim:=true

# ── Telemetry logs are saved to: ───────────────────────────────
ls ~/pug_rl_logs/*.jsonl
```

> **Warning:** When starting the RL node on hardware, the robot will attempt to stand and walk immediately. Hold it suspended by the chassis when first testing, and lower it to the ground only after verifying the leg motions look correct.

---

## Hardware Tuning (Physical Sim-to-Real)

The following constants at the top of `pug_rl_node.py` can be tuned to correct physical mounting offsets without retraining:

```python
# ── Hardware Tuning Offsets (Radians) ─────────────────────
# Positive = swing leg FORWARD, Negative = swing leg BACKWARD
HW_THIGH_OFFSET_FRONT = 0.25   # Shift front thighs forward
HW_THIGH_OFFSET_BACK  = 0.00   # Shift back thighs
HW_CALF_OFFSET_FRONT  = 0.00
HW_CALF_OFFSET_BACK   = 0.00
```

---

## Repository Structure

```
rospug_ws/
├── Dockerfile                       # Deployment image (ROS Melodic, Ubuntu 18.04)
├── Dockerfile.train                 # Training image  (CUDA 12.6, Ubuntu 24.04)
├── docker-compose.yml               # Both services: rospug_train + rospug_deploy
├── docker-entrypoint.sh             # Deployment entrypoint (sources ROS + workspace)
├── docker-entrypoint-train.sh       # Training entrypoint  (GPU check, no ROS)
├── hardware_run_log/                # Telemetry from physical hardware runs (CSV + JSONL)
├── papers/
│   ├── Visual CPG-RL.pdf            # PMTG architecture reference
│   ├── SYNLOCO.pdf                  # CPG + RL hybrid locomotion baseline
│   └── SYNLOCO-VE_*.pdf             # Neural velocity estimator architecture (Section 4.2)
├── src/
│   ├── pug_description/             # Official Hiwonder URDF, meshes, xacro
│   │   └── meshes/                  # 14× .STL files
│   ├── pug_bringup/
│   │   ├── launch/
│   │   │   ├── driver.launch        # Minimal hardware stack (servos + IMU + camera)
│   │   │   └── base.launch          # Full stack (includes lidar, oled, joystick)
│   │   └── scripts/
│   │       └── pug_rl_node.py       # RL deployment node (hardware + sim modes)
│   └── pug_driver/
│       └── ros_robot_controller/    # Hiwonder hardware SDK + ROS bridge
└── pug_rl/                          # RL sub-project (see pug_rl/README.md)
    ├── models/
    │   └── pug_scene.xml            # MuJoCo scene — warehouse with obstacles
    ├── visualize_gaits.py           # Hopf CPG visualiser + closed-loop IMU stabilisation
    ├── pug_env.py                   # Gymnasium environment (PugEnv) — 9-dim action space
    ├── train_ppo.py                 # MLP-PPO training script (Stable-Baselines3)
    ├── train_lstm.py                # RecurrentPPO LSTM training script (sb3-contrib)
    ├── eval_policy.py               # Headless / live / video policy evaluator
    ├── collect_ve_data.py           # SYNLOCO-VE: collects 50-step proprioception history dataset
    ├── train_ve.py                  # SYNLOCO-VE: trains MLP velocity estimator (512→256→128, ELU)
    ├── ve_dataset/
    │   ├── X_train.npy              # (500000, 2100) — 50 steps × 42 proprioceptive dims
    │   ├── Y_train.npy              # (500000, 3)    — ground-truth [vx, vy, vz]
    │   └── collect_log.txt          # Data collection run log
    ├── runs/
    │   ├── mixed_phase5_cpg_v2/     # ← CURRENT BEST MLP (4,059 ± 95 @ step 2.48M)
    │   │   ├── best_model.zip
    │   │   └── vecnormalize.pkl
    │   ├── mixed_phase8_gentle_highspeed/  # ← HW-SYNCED MLP (0.40 m/s cap)
    │   │   ├── best_model.zip
    │   │   └── vecnormalize.pkl
    │   ├── lstm_phase1_foundation/   # ← CURRENT LSTM BEST (deployed on hardware)
    │   │   ├── best_model.zip       ← DEPLOYED ON JETSON NANO
    │   │   └── vecnormalize.pkl
    │   └── ve_estimator/            # SYNLOCO-VE velocity estimator
    │       ├── ve_best.pt           ← BEST VE CHECKPOINT (epoch 197, val_loss=0.001048)
    │       ├── ve_best_scripted.pt  ← TorchScript export (for ROS deployment)
    │       └── train_log.txt        # Training log (200 epochs)
    └── README.md                    # Detailed technical documentation
```

---

## Hardware

| Component | Spec |
|---|---|
| Robot | Hiwonder ROSpug (12-DOF quadruped, 1.65 kg) |
| Servos | 12× HTS-30HS Serial Bus — **30 kg·cm / 2.94 N·m stall @ 12V**, 10.47 rad/s no-load, 0–240° / 1000 units |
| Power | 11.1V 3S LiPo (9.6V min – 12.6V max); measured sag ~50–170 mV under 12-servo hold |
| Onboard compute | Jetson Nano, Ubuntu 18.04, ROS Melodic |
| Perception | MS200 pulsed TOF Lidar (13.4m max range, 0.1m min, 7–15 Hz) |
| Dev machine | Acer Predator PT315-52, GTX 1650 Ti (4 GB VRAM), CUDA 12.6 |

---

## Hardware Characterisation — Key Measured Parameters

> Full dataset: `src/pug_bringup/scripts/hw_characterisation.json`  
> Full reference: `pug_rl/HW_CHARACTERISATION_README.md`  
> All measurements are **unloaded (robot suspended)**. Loaded re-runs are the highest-priority remaining task.

### Communications & Timing

| Metric | Value | RL Impact |
|--------|-------|-----------|
| Mean RTT | **21.0 ms** | True observation delay |
| RTT p5–p95 | **17–31 ms** | `DR_LATENCY_RANGE` (calibrated in `pug_env.py`) |
| Effective observation rate | **46.9 Hz** | Cannot poll servos faster than this |
| Command write rate (100 Hz, 12 servos) | ✅ **100.0 Hz** achieved | Policy can command at 100 Hz |
| **Actual Jetson inference rate** | **~49–51 Hz** | LSTM takes ~14 ms; effective rate is half the configured 100 Hz |
| Max RTT spike | 111.4 ms | Include in latency buffer; not a typical value |

> ⚠️ **SDK Timing Bug (Fixed):** The Hiwonder SDK's `bus_servo_set_position` expects duration in **seconds** (it multiplies by 1000 internally). Passing millisecond values (e.g. 33) caused the STM32 to block the serial bus for 33 seconds, leading to immediate `STALE READ!` timeouts when trying to query servo positions. This was corrected in both `collect_actuator_data.py` and `pug_rl_node.py`.
>
> ✅ **TX/RX Race Fixed:** A further bug caused the background reader thread's `buf_write` (read request) to collide on the serial port with the main loop's `buf_write` (position command), corrupting STM32 replies. Fixed by stopping the background reader before the sweep and reading the target servo **synchronously** after each write (`write → sleep(5ms) → read`).
>
> ✅ **Initial Positions Validated:** The data collector now correctly samples the resting physical angles before enabling torque. The measured physical neutral offsets (approx. `±24°` for hips, `±0.4°` for thighs, and `±6°` for calves) match the expected CAD assembly offsets and provide a stable zero-point for motion.

### Actuator Dynamics (Unloaded)

| Metric | Hip | Thigh | Calf |
|--------|-----|-------|------|
| **-3 dB bandwidth (Bode)** | **5.5 Hz** | **5.5 Hz** | **5.5 Hz** |
| Step rise time (large signal) | 120.3 ms | 78.4 ms | 100.7 ms |
| Step settling time (2%) | 237.3 ms | 231.9 ms | 221.6 ms |
| Backlash | 0.00021 rad | 0.00021 rad | **0.00168 rad** |
| Global MAE (Actuator-Net training data) | — | — | **0.1837 rad (10.52°)** |

> CPG commands above **1.5 Hz** accumulate >40° phase lag on the thigh. Calf has 8× more backlash than hip/thigh due to the four-bar linkage.

### Joint Configuration — Validated Hardware Reference

> ✅ All values below are validated on physical hardware (`actuator_dataset_merged_corrected_v6.json`, 2026-08-14).  
> Full reference: `actuator_data/actuator_data_collection.md` Section 1.

#### Servo ID Mapping & URDF Joint Limits

| Joint | Servo ID | URDF Min (rad) | URDF Max (rad) | URDF Min (°) | URDF Max (°) |
|---|---|---|---|---|---|
| FR_hip | 1 | -0.6 | +0.6 | -34.4° | +34.4° |
| FR_thigh | 2 | -1.2 | +1.2 | -68.8° | +68.8° |
| FR_calf | 3 | -1.5 | +1.5 | -85.9° | +85.9° |
| FL_hip | 4 | -0.6 | +0.6 | -34.4° | +34.4° |
| FL_thigh | 5 | -1.2 | +1.2 | -68.8° | +68.8° |
| FL_calf | 6 | -1.5 | +1.5 | -85.9° | +85.9° |
| BR_hip | 7 | -0.6 | +0.6 | -34.4° | +34.4° |
| BR_thigh | 8 | -1.2 | +1.2 | -68.8° | +68.8° |
| BR_calf | 9 | -1.5 | +1.5 | -85.9° | +85.9° |
| BL_hip | 10 | -0.6 | +0.6 | -34.4° | +34.4° |
| BL_thigh | 11 | -1.2 | +1.2 | -68.8° | +68.8° |
| BL_calf | 12 | -1.5 | +1.5 | -85.9° | +85.9° |

#### Validated Neutral (Stable Stand) Rest Positions

Measured with torque **off**, robot on flat ground. These are the physical mechanical zeros.

| Joint | Rest Position (rad) | Rest Position (°) |
|---|---|---|
| FR_hip | **-0.4147** | -23.8° |
| FR_thigh | **+0.0063** | +0.4° |
| FR_calf | **-0.1005** | -5.8° |
| FL_hip | **+0.4147** | +23.8° |
| FL_thigh | **-0.0063** | -0.4° |
| FL_calf | **-0.1047** | -6.0° |
| BR_hip | **-0.4231** | -24.2° |
| BR_thigh | **+0.0063** | +0.4° |
| BR_calf | **+0.1047** | +6.0° |
| BL_hip | **+0.4273** | +24.5° |
| BL_thigh | **-0.0063** | -0.4° |
| BL_calf | **+0.1005** | +5.8° |

> **⚠️ CRITICAL:** Do **NOT** apply these offsets in Isaac Lab! The simulated URDF has perfect geometry where `0.0` is exactly straight. These measured offsets are physical servo horn assembly misalignments unique to the real robot. You must only apply them (subtract them) in `pug_rl_node.py` on the Jetson Nano so the hardware behaves identically to the `0.0`-centered simulation.

#### PWM Kinematics Convention

The servo bus uses 0–1000 raw counts (0–240°). `RAD_TO_PWM ≈ 238.7 counts/rad`.
Following a rigorous manual re-calibration, the true physical baseline PWM values for the ideal 0-degree stance are:

| Servo IDs | Joints | Center PWM (0 rad) | PWM Sign | Note |
|---|---|---|---|---|
| 1, 4, 7, 10 | All Hips | **500** | **+1** | Symmetrical outward swing on positive control |
| 2, 8 | FR_thigh, BR_thigh | **300** | **-1** | URDF specifies negative angle for forward swing. Center is offset by +45° physically. |
| 5, 11 | FL_thigh, BL_thigh | **700** | **-1** | URDF specifies negative angle for forward swing. Center is offset by -45° physically. |
| 6, 9 | FL_calf, BR_calf | **500** | **+1** | Standard forward fold. |
| 3, 12 | FR_calf, BL_calf | **500** | **-1** | Diagonally mirrored four-bar linkage. |

### IMU (Static, Flat Surface, n=250)

| Axis | Gyro Bias (rad/s) | Gyro Noise σ | Accel Bias (m/s²) | Accel Noise σ |
|------|-------------------|--------------|--------------------|---------------|
| X (forward) | +0.01169 | 0.00229 | +0.046 | **0.238** |
| Y (lateral / roll axis) | -0.00525 | **0.01423** | **+0.589** | 0.033 |
| Z (vertical) | -0.00133 | 0.00261 | +0.052 (≈ g) | 0.162 |

> ⚠️ Y-axis accel bias (+0.589 m/s²) and gyro noise (6× X/Z) are anomalously high — investigate before EKF integration.  
> ⚠️ ROS driver hardcodes covariance at 0.0004; measured X-axis variance is **141× larger** (0.0566).  
> ⚠️ `/ros_robot_controller/imu_raw` publishes empty quaternions (zeros). The `imu_filter` complementary filter in `driver.launch` is required to get valid orientation. The `pug_rl_node.py` contains an accelerometer-based fallback for the raw topic.

---

## Hardware Run Log Analysis

> Logs stored in: `hardware_run_log/`  
> 3 successful initial runs totalling ~96 seconds, plus 14 newly analyzed crash events (`pug_rl_20230302_211339.jsonl`).

| Run | Steps | Duration | Effective Hz | Key Observations |
|-----|-------|----------|-------------|-----------------|
| `pug_rl_20230302_210227.csv` | 749 | 24s | ~31 Hz | First successful run; roll/pitch=0 (IMU bug) |
| `pug_rl_20230302_210447.csv` | 1200 | 34s | ~35 Hz | Vel drift to +6.9 m/s (IMU bug propagating) |
| `pug_rl_20260717_192301.csv` | 1839 | 39s | **~49 Hz** | Best run; only 0.1% spikes; IMU still zeros |
| `pug_rl_20230302_211339.jsonl`| >2000 | 45s | ~50 Hz | **14 crash events.** Policy learned an asymmetrical "limp" (LF thigh -0.55 rad vs RF thigh +0.05 rad) causing roll instability at speed. |
| `pug_rl_20230302_212621.jsonl`| >1000 | ~25s | ~50 Hz | **Violent backflip on stand.** Discovered the "Ghost Actuator Bug" (scaled `ctrl` feedback) and inverted URDF thigh mapping. |

> **Critical findings:** 
> 1. The original runs showed `roll=0.0° pitch=0.0°`. The quaternion reconstruction fix has been applied. 
> 2. The policy developed a severe asymmetrical limp. This was patched in Phase 9 by adding `W_ACTION_MAG` penalties and `±0.015m` Center-of-Mass domain randomization in MuJoCo to force symmetric gait learning. (An initial `±0.03m` shift proved too severe, causing a "suicide collapse" that was resolved by reducing the shift and bumping `W_TERMINATE` to `-100.0`).
> 3. Hardware safe-limits were imposed: **100-degree (416.6 PWM)** absolute limit to prevent mechanical binding. A recovery gate was added to reset to neutral stance if the IMU signal goes stale.
> 4. **Fake Joint Data (Sim-to-Real Gap):** The original node echoed raw RL commands as observations because the PWM servos lack hardware encoders. This caused the policy to assume infinitely fast servos. **Fixed** in `pug_rl_node.py` by implementing a First-Order Actuator Dynamics Model (Low-Pass Filter, tau=0.04s) to simulate the physical phase lag and mechanical inertia of the servos.
> 5. **Actuator Data Collection Kinematics Bug:** A critical bug in `collect_actuator_data.py` used a 180° mapping and assumed all servos had `750` PWM neutral. In reality, ROSPug uses 240° mapping and varying offsets (e.g. ±45° on thighs, `600/400` on hips). This caused the excitation signal to slam the servos into the robot's physical chassis, resulting in falsely measured "huge mechanical offsets" (up to 65°). The script has been rewritten to perfectly match `pug_rl_node.py` kinematics.
> 6. **The "Ghost Actuator" Bug (Violent Backflips):** To prevent hardware thrashing, CPG amplitudes were previously scaled down by 50% in `pug_rl_node.py` just before being written to PWM. However, because the node uses the commanded `ctrl` as fake encoder feedback (`self._joint_pos`), the policy observed its legs only moving half the distance it commanded. It interpreted this as the legs being "stuck", so it maximally saturated its outputs (`alpha=0.94`) to force movement, resulting in violent backflips. **Fix:** Hardware scaling removed from the node; the policy must be natively retrained with smaller, hardware-safe CPG amplitudes (`THIGH_AMP=0.125`, `CALF_AMP=0.36`) in Isaac Lab.
> 7. **URDF Joint Mapping & Backward Walking:** Hardware testing revealed the robot walking backwards. Deep inspection of the Isaac Lab URDF revealed that for **all four legs**, a forward swing requires a **negative** thigh angle. `_action_to_pwm` was corrected to rigidly map `-ctrl` for all thighs and restore the diagonal symmetry of the physical calf servos (`FL/BR+`, `FR/BL-`).
> 8. **Violent Pitch (Observation Mismatch):** In Isaac Lab, the nominal `default_joint_pos` for the front thighs is `[-0.15, 0.15]` to angle the legs forward for balance. The node was initializing with `[0.0, 0.0]`. When handed to the policy, the policy saw a massive `0.15` rad error in its starting state and violently corrected it. **Fixed:** Node perfectly mirrors Isaac Lab `default_joint_pos`.
---

## Project Status

| Milestone | Status |
|---|---|
| Docker + MuJoCo environment | ✅ Done |
| URDF → MuJoCo pipeline | ✅ Done |
| Physics sanity (kp, damping, torque limits) | ✅ Done |
| Hopf CPG open-loop gait (Trot / Amble / Walk) | ✅ Done |
| Turning manoeuvres (AA-amp, ASL, Tank spin) | ✅ Done |
| Closed-loop IMU roll/pitch stabilisation | ✅ Done |
| 60-ray LiDAR (12 sectors × 5 sub-rays, min-pooled) | ✅ Done |
| MuJoCo model symmetrisation (mass, inertia, joints) | ✅ Done |
| Gymnasium `pug_env.py` | ✅ Done |
| PPO residual policy training (Phase 1 — survival) | ✅ Done |
| PPO residual policy training (Phase 2 — velocity + posture) | ✅ Done |
| **Multi-gait blending (Option B) — parallel CPG + α mixing** | ✅ Done |
| **Dynamic duty factor parameterisation (speed-scaled, Robilliard 2007)** | ✅ Done |
| **9-dim action space (8× joint + 1× mixing weight α)** | ✅ Done |
| **Warehouse obstacle scene (`pug_scene.xml`)** | ✅ Done |
| Live 3D viewer + video recording from eval | ✅ Done |
| Phase 3 — faster CMD_VX range, W_FWD_VEL boost | ✅ Done |
| Phase 4 — reward kernel tuning (σ=0.15), VecNorm analysis | ✅ Done |
| **Phase 5 v1** — `--no-norm` bug caused collapse (aborted) | ✅ Done |
| **Phase 5 v2 — faster CPG (Trot 2 Hz), correct VecNorm resume** | ✅ Done |
| **SYNLOCO-VE — data collection (500k steps, 34 min)** | ✅ Done |
| **SYNLOCO-VE — velocity estimator MLP training (200 epochs)** | ✅ Done |
| **SYNLOCO-VE — VE accuracy: MAE vx=1.29 cm/s, vy=1.17, vz=1.19** | ✅ Done |
| **Hardware characterisation suite (17 tests, multi-joint Bode/Step/Backlash/IMU)** | ✅ Done |
| **`hw_characterisation.json` — ground truth dataset for DR calibration** | ✅ Done |
| **Hardware sync — `DR_LATENCY_RANGE` calibrated to 17–31 ms (Test 8)** | ✅ Done |
| **`CMD_VX_RANGE` capped to 0.40 m/s (5.5 Hz actuator bandwidth limit)** | ✅ Done |
| **Phase 6 — HW-sync DR calibration (`mixed_phase6_hw_sync`)** | ✅ Done |
| **Phase 7 — High-speed curriculum attempt (30% bias — caused collapse)** | ✅ Done |
| **Phase 8 — Gentle high-speed curriculum (15% bias — stable)** | ✅ Done |
| **LSTM architecture — `train_lstm.py` with RecurrentPPO + LSTM(512)→FC(256)→FC(128)** | ✅ Done |
| **LSTM Phase 1 — Foundation training (500k steps, ~1,080 eval reward)** | ✅ Done |
| **`pug_rl_node.py` hardware bridge — `SetJointAngle` PWM publisher, IMU fallback, hardware/sim toggle** | ✅ Done |
| **3 successful physical hardware runs (~96s total execution)** | ✅ Done |
| **IMU quaternion reconstruction fix (accelerometer fallback → valid quaternion)** | ✅ Done |
| **JSONL telemetry logging (streaming, crash-safe)** | ✅ Done |
| **Hardware Guardrails: 100° servo limits, IMU stale recovery gate, Vel Ramp-up** | ✅ Done |
| **Domain Randomization: ±0.015m CoM asymmetry injected, W_ACTION_MAG penalty** | ✅ Done |
| **Suicide Collapse Fix: W_TERMINATE penalty increased to -100.0** | ✅ Done |
| **Checkpoint Bug Fix: SaveVecNormalizeCallback added to train_lstm.py** | ✅ Done |
| **Learning Rate Decay: Linear schedule added to train_ppo.py and train_lstm.py to improve late-stage convergence** | ✅ Done |
| **LSTM Phase 2, 3, & 4 — Symmetry recovery and fine-tuning on Kaggle** | ✅ Done |
| **URDF → Isaac Sim pipeline (`scripts/xacro_to_urdf.py`, physics-calibrated)** | ✅ Done |
| **`isaac_sim_assets/` — validated URDF + 14 STL meshes for Isaac Sim import** | ✅ Done |
| **Sim-to-Real Bug Fix: Actuator Data Collection kinematics corrected** | ✅ Done |
| **Sim-to-Real Bug Fix: Joint Mapping, Ghost Actuator, and URDF Stand Pose fixed** | ✅ Done |
| Re-run Actuator Data Collection with fixed kinematics mapping | 🔲 Next |
| Retrain Actuator-Net and RL Policy with safe HW CPG amplitudes (`THIGH_AMP=0.125`) | 🔲 Next |
| Retrain at 50 Hz (match Jetson actual throughput) | 🔲 Next |
| Add orientation noise domain randomisation to `pug_env.py` | 🔲 Next |
| Create `pug_rl_hw.launch` single-command hardware launch | ✅ Done |
| Validate IMU quaternion fix on hardware (verify non-zero roll/pitch in logs) | 🔲 Next |
| Loaded actuator dynamics (Tests 6, 7 on ground) | 🔲 Next |
| SYNLOCO-VE — integrate VE into ROS deployment node | 🔲 Next |

---

---

## Migration to Isaac Sim / Isaac Lab

> **Decision date:** August 2026  
> **Status: Active migration** — CPG-RL LSTM architecture is being ported to Isaac Lab. MuJoCo training (`pug_env.py` + `pug_scene.xml`) remains in the repo as the validated reference baseline.

After completing the MuJoCo-based training pipeline (Phases 1–8, LSTM Phase 1, 3 hardware runs), the decision was made to migrate RL training to **NVIDIA Isaac Sim** running **Isaac Lab** as the RL framework. The core **CPG-RL architecture and LSTM policy are completely unchanged** — only the physics backend and training infrastructure are being swapped.

### Why Isaac Sim over MuJoCo MJX (GPU-Accelerated MuJoCo)

Before committing to Isaac Sim, **MuJoCo XLA (MJX)** was trialled as a GPU-acceleration path for MuJoCo. MJX was rejected because it introduced more problems than it solved:

| Issue | MuJoCo MJX | Isaac Sim / Isaac Lab |
|---|---|---|
| **GPU env startup** | 2–40 min XLA JIT compile per session | Seconds — no JIT compilation |
| **Max env count (full fidelity)** | ~64 (OOM with full LiDAR + CPG) | Thousands — linear with VRAM |
| **LiDAR simulation** | Had to be mocked (stripped from XML) | Native RTX ray tracing, full 60-ray config |
| **API stability** | `jax.device_put_replicated` removed in JAX 0.4.30+ | Stable NVIDIA-maintained API |
| **CPG warmup** | Had to be removed from `reset()` to reduce compile time | Runs natively, no modification needed |
| **Physics rate** | Halved to `PHYS_HZ=200` to reduce XLA graph size | Full rate supported natively |
| **Contact model** | MuJoCo soft-constraint (same limitation as CPU MuJoCo) | PhysX 5 SDF solver — sharper contacts |
| **Actuator filter** | Manual `timeconst` approximation | `DCMotorActuator` — first-class config |
| **Maintenance risk** | Every JAX version bump could silently break the pipeline | NVIDIA-backed, stable release cycle |

> **In short:** MJX was a dead-end trial — getting it to compile required surgically degrading the environment (mocked LiDAR, stripped obstacles, halved physics rate, removed CPG warmup). These are not acceptable trade-offs for a production sim-to-real pipeline. Isaac Sim provides the same GPU parallelism without any of these compromises.

### Why We Switched from MuJoCo to Isaac Sim

#### 1. Physics Fidelity — Contact Model
For legged locomotion, **contact physics is the dominant source of the sim-to-real gap**. MuJoCo uses a soft-constraint model (complementarity formulation), which can produce foot-skating artefacts and non-physical bounce at high simulation rates. Isaac Sim uses **NVIDIA PhysX 5** with GPU-accelerated rigid body dynamics and a position-based Signed Distance Field (SDF) contact solver — producing sharper, more physical foot–ground interactions that transfer better to hardware.

#### 2. Native Massively-Parallel Environments — No Overhead
Isaac Lab provides **native GPU environment vectorization** (up to thousands of parallel environments on a single GPU) with no JIT compilation step. Each parallel environment is a full physics simulation; there is no graph unrolling and no compile-time graph size explosion. Training environments launch in **seconds**, at higher environment count and full sensor fidelity than any JAX-based GPU pipeline.

#### 3. First-Class URDF / USD Import Pipeline
Isaac Sim ingests the `isaac_sim_assets/pug.urdf` directly (already generated and validated in this repo via `scripts/xacro_to_urdf.py`). The URDF is automatically converted to **USD (Universal Scene Description)**, NVIDIA's native asset format. This gives us:
- Per-link physics material overrides
- USD-native articulation with full joint drive API
- Persistent asset caching — no per-run conversion overhead

#### 4. Built-In Domain Randomization (Isaac Lab `EventManager`)
Isaac Lab ships a production-grade domain randomization API (`EventManager`) with native support for:
- Per-episode mass, CoM, friction, and motor parameter randomization
- Actuator model randomization (PD gains, latency, gear ratio)
- Terrain and ground texture randomization

This replaces the custom DR code in `pug_env.py` with a declarative configuration, reducing maintenance burden and making DR ranges reproducible and auditable.

#### 5. Accurate RTX-Based LiDAR Simulation
The MS200 LiDAR on the ROSpug is the primary exteroceptive sensor for obstacle avoidance. Isaac Sim uses **RTX ray tracing** to simulate range sensors with physically correct reflectance and occlusion — far more realistic than MuJoCo's geometric rangefinder. This closes a major sensor sim-to-real gap for future obstacle-course phases.

#### 6. Actuator Dynamics — First-Order Filter Native Support
Isaac Lab's `ActuatorNet` / `DCMotorActuator` model natively applies the first-order low-pass filter required to replicate the HTS-30HS servo latency (τ = 0.029 s, derived from the 5.5 Hz Bode bandwidth). In MuJoCo, this was approximated via a manual `timeconst` attribute. In Isaac Lab, this is a first-class simulation feature with direct hardware-specification config.

### What Is NOT Changing

| Component | Status |
|---|---|
| **CPG-RL Policy Architecture** | ✅ Unchanged — Coupled Hopf 12-oscillator CPG network |
| **LSTM Policy** | ✅ Unchanged — `LSTM(512) → FC(256) → FC(128)` brain |
| **9-Dim Action Space** | ✅ Unchanged — 8× joint amplitude deltas + mixing weight α |
| **Multi-Gait Blending (α)** | ✅ Unchanged — Trot/Walk parallel CPG with shared clock |
| **Hardware Deployment** | ✅ Unchanged — Jetson Nano, `pug_rl_node.py`, 50 Hz |
| **VecNormalize / Obs Stats** | ✅ Migrated — Isaac Lab env wrapper replicates normalisation |
| **Reward Function Structure** | ✅ Migrated — same terms, recalibrated weights |
| **MuJoCo as Reference Baseline** | ✅ Kept — `pug_scene.xml` and `pug_env.py` remain in the repo |

### Isaac Sim Import Quick Reference

```bash
# 1. Generate the physics-calibrated URDF asset
python3 scripts/xacro_to_urdf.py --output isaac_sim_assets/pug.urdf --strip-gazebo

# 2. Isaac Sim import: File → Import → URDF
#    - Fix Base Link  : FALSE  (quadruped must be free-floating)
#    - Joint Drive    : Position
#    - Merge Meshes   : FALSE  (keep per-link collision shapes)

# 3. After import — set in USD Articulation properties:
#    - Actuator low-pass filter τ = 0.029 s  (5.5 Hz HW bandwidth)
#    - Joint damping  = 0.8 N·m·s/rad         (from pug_scene.xml default)
#    - Armature       = 0.002 kg·m²            (MuJoCo default)
```

> See `isaac_sim_assets/` for the pre-generated URDF and meshes. See the `Isaac Sim Export` section in `pug_rl/README.md` for the full regeneration workflow.

---

## Training History

### MLP Policy (PPO + MlpPolicy)

| Run | Cumul. Steps | Best Eval Reward | Avg Speed | Key Changes |
|---|---|---|---|---|
| `mixed_phase2_run1` | 1M | ~3,702 | ~0.06 m/s | Baseline mixed-gait blending |
| `mixed_phase2_run1_continued` | 2M | ~3,909 | ~0.08 m/s | Resume, no changes |
| `mixed_phase3_fast` | 3M | ~3,895 | ~0.08 m/s | CMD_VX → (−0.1, +0.6), W_FWD_VEL → 2.5 |
| `mixed_phase4_speed` | 4M | 3,889 ± 321 | ~0.10 m/s | σ=0.08→collapse at 2.15M; reverted to 0.15 |
| `mixed_phase5_cpg` | ~4.5M | — | — | Aborted — `--no-norm` stripped VecNormalize |
| `mixed_phase5_cpg_v2` | 6M | **4,059 ± 95** | **~0.12 m/s** | Trot 2 Hz, correct VecNorm resume, lr=5e-5 |
| `mixed_phase6_hw_sync` | 6.5M | ~2,182 | ~0.22 m/s | DR synced to hw_characterisation.json; latency (17–31 ms) |
| `mixed_phase7_highspeed` | 7M | ~1,800 | ~0.25 m/s | 30% high-speed curriculum — caused collapse at step 450k |
| `mixed_phase8_gentle_highspeed` | 7.5M | ~2,182 | ~0.22 m/s | 15% gentle curriculum; CMD_VX capped at 0.40 m/s |
| `ve_estimator` (SYNLOCO-VE) | — | val_loss=0.001048 | MAE vx=1.3 cm/s | 500k-step dataset, 200-epoch MLP training |

> **MLP best model:** `pug_rl/runs/mixed_phase8_gentle_highspeed/best_model.zip`  
> 100% survival at 0.22 m/s; fails above 0.40 m/s due to hardware actuator bandwidth (not an RL failure).

### LSTM Policy (RecurrentPPO + MlpLstmPolicy)

| Run | Steps | Best Eval Reward | Architecture | Key Changes |
|---|---|---|---|---|
| `lstm_phase1_foundation` | 500k | ~1,080 | LSTM(512)→FC(256)→FC(128) | Fresh training; interrupted, resumed on Kaggle GPU |
| `lstm_phase2` to `5` | +2.5M | — | same | Kaggle T4 GPU resume from phase 1 best_model |
| `lstm_phase6_foundation` | +448k | ~212 | same | Resolving asymmetric limp via penalty fixes; currently in early survival phase (~240 steps eval). |

> **LSTM current best (deployed on hardware):** `pug_rl/runs/lstm_phase1_foundation/best_model.zip`  
> 3 hardware runs completed. Robot walks for ~24–39s. Symmetric leg motion confirmed. IMU orientation feedback being fixed.

---

## Key Paper: Visual CPG-RL

> **"Visual CPG-RL: Learning Central Pattern Generators for Visually-Guided Legged Locomotion"**  
> Located at `papers/Visual CPG-RL: Learning Central Pattern Generators.pdf`

| Paper Finding | How We Applied It |
|---|---|
| **PMTG architecture**: RL policy modulates CPG setpoints rather than raw joint angles | 9-dim action space modulates `Δthigh_amp`, `Δhip_amp`, and mixing weight α on top of the Hopf CPG prior |
| **Residual action formulation**: policy outputs *deltas* on CPG parameters | `curr_thigh_amp = base_amp + action[i]`, clamped to safe range |
| **MLP policy is competitive and latency-robust** for flat-terrain locomotion | `MlpPolicy` in `train_ppo.py` — MLP baseline phases 2–8 |
| **LSTM policy has better energy efficiency and velocity tracking** | `MlpLstmPolicy` in `train_lstm.py` — LSTM(512)→FC(256)→FC(128), `DummyVecEnv` |
| **LSTM is catastrophically sensitive to latency distribution shift** | `DR_LATENCY_RANGE` locked to empirical 17–31 ms; never widen arbitrarily |
| **CPG warm-start**: initialising from a working CPG prior prevents degenerate standing solutions | Training starts from a working Trot CPG |
| **Reward shaping**: exponential velocity tracking (`exp(-err²/σ)`) is smoother than L2 in early training | `r_lin = exp(-‖err‖² / 0.15)` — σ tuned per phase |

---

## Key References

| Resource | Purpose |
|---|---|
| Visual CPG-RL (in `papers/`) | PMTG architecture, LSTM latency findings, reward shaping |
| **SYNLOCO** (in `papers/`) | CPG + RL hybrid locomotion framework; basis for SYNLOCO-VE |
| **SYNLOCO-VE** (in `papers/`) | Neural velocity estimator architecture (3-layer MLP, ELU, Section 4.2) |
| Su et al. 2024 — *Drones 8, 323* | Coupled Hopf oscillator concept adapted for 12-oscillator quadruped leg-phase network |
| **Gait characterisation and classification in horses** (`papers/`) | Biomechanical ground truth: duty factor decays dynamically with speed |
| Sprowitz et al. — *Oncilla Robot* (Frontiers 2018) | AA-amp and ASL turning strategies |
| Bellegarda & Ijspeert 2022 — *IROS* | PMTG: RL modulating CPG oscillator setpoints directly |
| [Hiwonder ROSpug Wiki](https://wiki.hiwonder.com/projects/ROSPug/en/latest/) | Physical robot documentation |