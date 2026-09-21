# ROSPug RL

Reinforcement learning locomotion pipeline for the **Hiwonder ROSpug** 12-DOF quadruped robot.

> **Current stack (v46+):** Trains a residual PPO policy on top of a Hopf-oscillator CPG prior in **Isaac Lab / Isaac Sim** (Ubuntu 24.04, CUDA), then transfers to hardware via a ROS Melodic node on the Jetson Nano. Training uses the `rospug` Isaac Lab extension at `/home/chaitanya/rospug`.
>
> **(Legacy, archived):** An earlier version used MuJoCo + Stable-Baselines3. All MuJoCo scripts (`pug_rl/train_ppo.py`, `pug_rl/train_lstm.py`, `pug_rl/pug_env.py`) and runs (`pug_rl/runs/`) are kept for reference but are **no longer the active training path.**

The policy uses an **8-dim action space** — 4× delta_thigh + 4× delta_hip — as residual corrections on top of the CPG prior. The CPG drives the calf joints directly. One policy architecture is supported in the current stack:
- **MLP (feedforward)** — RSL-RL PPO — fast inference at 30 Hz on Jetson Nano, current deployment baseline.

---

## Architecture

![Coupled Hopf CPG Equation](pug_rl/12-Oscillator_Coupled_Hopf_CPG_Network.png)

Two separate environments keep the RL training stack and the ROS deployment stack independent:

| Environment | Location | Base | Purpose |
|---|---|---|---|
| **Isaac Lab training** | `~/rospug` (Isaac Lab extension) | Ubuntu 24.04, Python 3.10, CUDA | RSL-RL PPO training, Isaac Sim physics, TensorBoard |
| **ROS deployment** | `~/rospug-cpg-rl` (this repo) | Ubuntu 18.04 + ROS Melodic (Jetson Nano) | Hardware inference, servo control, IMU, telemetry |

> **Docker containers** (`Dockerfile` / `Dockerfile.train`) exist and are kept for reference, but active development uses the native Isaac Lab venv (`~/isaacsim-env`) for training and the Jetson's native ROS Melodic for deployment.

## Quick Start — Training (Isaac Lab / rospug)

> **This is the active training path.** Legacy MuJoCo scripts (`pug_rl/train_ppo.py`, `pug_rl/train_lstm.py`) are kept in `pug_rl/` for reference but are no longer used.

```bash
# Activate Isaac Lab venv
source ~/isaacsim-env/bin/activate
cd ~/rospug

# Train from scratch (Run 36+ style)
python scripts/rsl_rl/train.py --task RosPug-Direct-v0 --headless

# Resume from a specific checkpoint
python scripts/rsl_rl/train.py --task RosPug-Direct-v0 --headless \
    --load_run 2026-09-08_10-50-53 --checkpoint model_4000.pt

# Play / visualise a checkpoint
python scripts/rsl_rl/play.py --task RosPug-Direct-v0 \
    --load_run 2026-09-08_10-50-53 --checkpoint model_4000.pt

# Export policy to ONNX (done automatically by play.py → logs/.../exported/)
# Then copy to the robot deployment folder:
cp logs/rsl_rl/rospug_cpg_rl/2026-09-08_10-50-53/exported/policy.onnx \
   ~/rospug-cpg-rl/src/pug_bringup/scripts/exported/
cp logs/rsl_rl/rospug_cpg_rl/2026-09-08_10-50-53/exported/policy.onnx.data \
   ~/rospug-cpg-rl/src/pug_bringup/scripts/exported/
cp logs/rsl_rl/rospug_cpg_rl/2026-09-08_10-50-53/exported/policy.pt \
   ~/rospug-cpg-rl/src/pug_bringup/scripts/exported/

# obs_stats.npz is NOT auto-exported by play.py — extract manually:
python3 << 'EOF'
import torch, numpy as np
CKPT = "logs/rsl_rl/rospug_cpg_rl/2026-09-08_10-50-53/model_4000.pt"
ckpt = torch.load(CKPT, map_location='cpu', weights_only=False)
actor = ckpt['actor_state_dict']
np.savez(
    "../rospug-cpg-rl/src/pug_bringup/scripts/exported/obs_stats.npz",
    mean=actor['obs_normalizer._mean'].numpy().astype('float32').squeeze(),
    var=actor['obs_normalizer._var'].numpy().astype('float32').squeeze(),
)
EOF

# Launch TensorBoard
tensorboard --logdir logs/rsl_rl --host 0.0.0.0 --port 6006
```

**Training key config files:**

| File | Purpose |
|---|---|
| `source/rospug/rospug/tasks/direct/rospug/rospug_env.py` | Environment, CPG, rewards, observations |
| `source/rospug/rospug/robots/cpg.py` | CPG amplitudes, signs, scales |
| `source/rospug/rospug/tasks/direct/rospug/agents/rsl_rl_ppo_cfg.py` | PPO hyperparameters |

<details>
<summary>▶ Legacy: Docker-based MuJoCo/SB3 training (archived)</summary>

```bash
# Build the training image (first time: ~15 min)
docker compose build rospug_train

# Start an interactive session
docker compose run --rm -w /root/pug_ws rospug_train bash

# Inside the container — headless MuJoCo gait visualiser
python3 pug_rl/visualize_gaits.py --gait trot
python3 pug_rl/visualize_gaits.py --gait trot --turn-strategy tank --turn-rate 1.0

# Train MLP from scratch (Stable-Baselines3)
python3 pug_rl/train_ppo.py --run-name my_run --timesteps 1000000

# Resume MLP from checkpoint
python3 pug_rl/train_ppo.py \
    --resume pug_rl/runs/mixed_phase8_gentle_highspeed/best_model \
    --timesteps 1000000 --run-name mixed_phase9 --lr 1e-5

# Train LSTM from scratch (sb3-contrib RecurrentPPO, 3M steps recommended)
python3 pug_rl/train_lstm.py \
    --run-name lstm_phase1_foundation --timesteps 3000000 --lr 2e-4

# Evaluate MLP
python3 pug_rl/eval_policy.py \
    --run pug_rl/runs/mixed_phase8_gentle_highspeed \
    --episodes 3 --vx 0.3 --vy 0.0 --yaw 0.0

# Evaluate LSTM (--recurrent required)
python3 pug_rl/eval_policy.py \
    --run pug_rl/runs/lstm_phase1_foundation \
    --episodes 3 --vx 0.3 --vy 0.0 --yaw 0.0 --recurrent

# TensorBoard
tensorboard --logdir pug_rl/runs --host 0.0.0.0 --port 6006
```

**Command velocity limits** (Phase 8 / LSTM Phase 1 — hardware-capped):

| Parameter | Min | Max | Note |
|---|---|---|---|
| `--vx` (forward) | −0.1 m/s | **+0.40 m/s** | Capped to 5.5 Hz servo bandwidth limit |
| `--vy` (lateral) | −0.1 m/s | +0.1 m/s | |
| `--yaw` (turn rate) | −0.4 rad/s | +0.4 rad/s | |

> `eval_policy.py` uses `--run <run_dir>` and auto-loads `best_model.zip` + `vecnormalize.pkl`. Add `--recurrent` for any LSTM checkpoint.

Available `--gait`: `trot`, `amble`, `walk`, `all` | `--turn-strategy`: `none`, `aa`, `asl`, `tank`
</details>

## Quick Start — Deployment / ROS (Gazebo Simulation)

> **Note:** Active deployment no longer uses Docker. The ROS node runs natively on the Jetson Nano under ROS Melodic. Gazebo simulation is available for local testing.

```bash
# (On development machine with ROS Melodic + catkin workspace built)
cd ~/rospug-cpg-rl
source devel/setup.bash

# Run the RL policy in Gazebo simulation (open-loop CPG test)
roslaunch pug_bringup pug_rl_hw.launch open_loop:=true sim:=true

# Run RL closed-loop in simulation
roslaunch pug_bringup pug_rl_hw.launch sim:=true
```

<details>
<summary>▶ Legacy: Docker-based Gazebo simulation (MuJoCo/SB3 era)</summary>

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

# Run the RL policy in Gazebo simulation (old SB3 .zip model)
~/rl_venv/bin/python src/pug_bringup/scripts/pug_rl_node.py \
    _model_path:=best_model.zip _recurrent:=true _sim:=true
```
</details>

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

# 1. Stop the background auto-start service (locks the serial port otherwise)
sudo systemctl stop pug_bringup.service
sudo systemctl disable pug_bringup.service    # prevent it restarting on reboot

# 2. Kill any stale ROS processes
sudo killall -9 rosmaster roslaunch python python3

# 3. Start ROS master (in a separate terminal or screen session)
roscore &

# 4. Launch the RL node (recommended — uses the launch file with all correct params)
roslaunch pug_bringup pug_rl_hw.launch

# ── Common overrides ─────────────────────────────────────────
# Open-loop CPG only (no RL, safe for testing servo motion):
roslaunch pug_bringup pug_rl_hw.launch open_loop:=true

# Custom forward velocity (default 0.2 m/s):
roslaunch pug_bringup pug_rl_hw.launch cmd_vx:=0.15

# Custom policy path:
roslaunch pug_bringup pug_rl_hw.launch model_path:=/abs/path/to/policy.onnx

# ── Telemetry logs are saved to: ───────────────────────────────
ls ~/pug_rl_logs/*.jsonl
```

<details>
<summary>▶ Legacy: Direct Python invocation (before pug_rl_hw.launch existed)</summary>

```bash
# Install Python 3.8 venv dependencies (one-time setup)
~/rl_venv/bin/pip install --trusted-host pypi.org --trusted-host pypi.python.org \
    --trusted-host files.pythonhosted.org netifaces numpy scipy stable-baselines3 sb3-contrib

# Start the minimal hardware drivers separately (old flow required this)
roslaunch pug_bringup driver.launch

# Direct node invocation (old SB3 .zip model, 50 Hz, recurrent LSTM)
cd ~/pug/src/pug_bringup/scripts
~/rl_venv/bin/python pug_rl_node.py \
    _model_path:=best_model.zip \
    _recurrent:=true \
    _ctrl_hz:=50

# Hardware mode (non-recurrent MLP, old style):
~/rl_venv/bin/python pug_rl_node.py _model_path:=best_model.zip _recurrent:=true

# Gazebo simulation mode (old style):
~/rl_venv/bin/python pug_rl_node.py _model_path:=best_model.zip _recurrent:=true _sim:=true
```
</details>

> **Warning:** When starting the RL node on hardware, the robot will attempt to stand and walk immediately. Hold it suspended by the chassis when first testing, and lower it to the ground only after verifying the leg motions look correct.

### Observation Normaliser (`obs_stats.npz`)

The policy was trained with an `EmpiricalNormalization` wrapper that records the running mean and variance of every observation dimension. The hardware node applies the same normalisation at inference time:
```
obs_normalized = clip((obs - mean) / sqrt(var + 1e-8), -10.0, +10.0)
```
The file **must** be placed alongside `policy.onnx` in `src/pug_bringup/scripts/exported/` before each hardware run. Without it, the node will warn and run un-normalised (strongly discouraged — the policy will receive completely OOD inputs and output erratic actions).

**Regenerating after a new training run:**
```bash
# Extract the normaliser from the model checkpoint
source ~/isaacsim-env/bin/activate
python3 << 'EOF'
import torch, numpy as np
CKPT = "/path/to/logs/.../model_XXXX.pt"   # ← update to your checkpoint
OUT  = "src/pug_bringup/scripts/exported/obs_stats.npz"
ckpt = torch.load(CKPT, map_location='cpu', weights_only=False)
actor = ckpt['actor_state_dict']
mean = actor['obs_normalizer._mean'].numpy().astype(np.float32).squeeze()
var  = actor['obs_normalizer._var'].numpy().astype(np.float32).squeeze()
np.savez(OUT, mean=mean, var=var)
print(f"Saved {mean.shape[0]}-dim obs_stats to {OUT}")
EOF
```

> ⚠️ **Zero-variance dims (dims 1 & 2 — `vy` and `yaw_rate`):** These commands were always `0` during training (`DR_STAGE=0`, straight-line only), so their variance is `0.0`. The normaliser produces `(0−0)/√(0+1e-8) = 0.0` — safe when the command is zero. However, **if you ever command non-zero `vy` or `yaw_rate`, those observation dimensions will be heavily out-of-distribution** and the policy may behave erratically. A new training run with mixed heading/lateral commands is needed before non-zero `vy`/`yaw` can be safely used.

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
rospug-cpg-rl/                           # ← This repo (ROS deployment)
├── Dockerfile                           # Legacy deployment image (ROS Melodic, Ubuntu 18.04)
├── Dockerfile.train                     # Legacy training image (CUDA 12.6, Ubuntu 24.04)
├── docker-compose.yml                   # Legacy: rospug_train + rospug_deploy services
├── README.md                            # This file
├── COMMANDS.md                          # Quick reference command cheatsheet
├── actuator_data/                       # Servo characterisation dataset
│   └── final_dataset/actuator_dataset.json  # Neutral PWM offsets for all 12 joints
├── isaac_sim_assets/                    # Isaac Sim-ready URDF + meshes
│   └── pug.urdf
├── hardware_run_log/                    # Per-run telemetry logs and analysis (JSONL)
│   ├── v49/  ← First clean RL run (zero recovery gate activations)
│   │   ├── README.md
│   │   └── pug_rl_*.jsonl
│   └── v50/  ← Latest run (hardware mitigation test)
│       ├── README.md
│       └── pug_rl_*.jsonl
├── pug_rl/                              # ⚠️ LEGACY MuJoCo/SB3 RL stack — ARCHIVED, not active
│   ├── models/pug_scene.xml            # MuJoCo scene (legacy)
│   ├── visualize_gaits.py              # Hopf CPG visualiser (shared with deployment node)
│   ├── pug_env.py                      # Legacy Gymnasium env (9-dim action, MuJoCo)
│   ├── train_ppo.py                    # Legacy MLP-PPO (Stable-Baselines3) — ARCHIVED
│   ├── train_lstm.py                   # Legacy RecurrentPPO LSTM (sb3-contrib) — ARCHIVED
│   ├── eval_policy.py                  # Legacy policy evaluator — ARCHIVED
│   └── runs/                           # Legacy SB3 checkpoints (.zip + vecnormalize.pkl)
└── src/                                # ROS Melodic catkin workspace
    ├── pug_bringup/
    │   ├── launch/
    │   │   ├── pug_rl_hw.launch        # ← PRIMARY LAUNCH FILE for hardware RL runs
    │   │   └── driver.launch           # Hardware driver (servos + IMU only)
    │   └── scripts/
    │       ├── pug_rl_node.py          # ← MAIN DEPLOYMENT NODE (Isaac Lab ONNX policy)
    │       └── exported/               # Deployed model artefacts (copy from ~/rospug/logs/.../exported/)
    │           ├── policy.onnx         # ONNX policy (exported by play.py)
    │           ├── policy.onnx.data    # ONNX external data
    │           ├── policy.pt           # TorchScript policy (JIT export)
    │           └── obs_stats.npz       # Observation normaliser (mean + var, 52-dim, extracted manually)
    ├── pug_description/                # URDF + meshes
    └── pug_driver/
        └── ros_robot_controller/       # Hiwonder hardware SDK + ROS bridge
```

> **Active training repo:** `~/rospug` (Isaac Lab extension, separate from this repo).  
> See the [Quick Start — Training](#quick-start--training-isaac-lab--rospug) section above for the current workflow.


---

## Hardware

| Component | Spec |
|---|---|
| Robot | Hiwonder ROSpug (12-DOF quadruped, 1.65 kg) |
| Servos | 12× HTS-30HS Serial Bus — **30 kg·cm / 2.94 N·m stall @ 12V**, 10.47 rad/s no-load, 0–240° / 1000 units |
| Power | 11.1V 3S LiPo (9.6V min – 12.6V max); measured sag ~50–170 mV under 12-servo hold |
| Onboard compute | Jetson Nano, Ubuntu 18.04, ROS Melodic |
| Perception | MS200 pulsed TOF Lidar (13.4m max range, 0.1m min, 7–15 Hz) |
| Dev machine | Lenovo LOQ, RTX 5050 (8 GB VRAM), CUDA 12.6 |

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
| **Actual Closed-Loop Rate** | **~20–25 Hz** | MLP + telemetry drops rate to ~40–50ms step gaps |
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
| Internal Servo Backlash | 0.00021 rad | 0.00021 rad | 0.00168 rad |
| External Output Play | N/A | N/A | **0.052–0.087 rad (3–5°)** |
| Global MAE (Cubic Fits) | N/A (Linear) | N/A (Linear) | **0.0157 rad (0.90°)** |

> CPG commands above **1.5 Hz** accumulate >40° phase lag on the thigh. The calf has ~250× more external backlash than the hip/thigh internal backlash due to the four-bar linkage.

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

| Servo IDs | Joints | Commanded Center (0 rad) | Encoder Readback (0 rad) | ctrl→PWM Direction | Physical Effect | Notes |
|---|---|---|---|---|---|---|
| 1 (FR_hip) | FR hip | **500** | **~395** | `-(ctrl)` → PWM↓ | PWM↑ moves front hips **Left** | Front hips are inverted vs back |
| 4 (FL_hip) | FL hip | **500** | **~595** | `-(ctrl)` → PWM↑ | PWM↑ moves front hips **Left** | Front hips are inverted vs back |
| 7 (BR_hip) | BR hip | **500** | **~597** | `+(ctrl)` → PWM↑ | PWM↑ moves back hips **Right** | |
| 10 (BL_hip) | BL hip | **500** | **~408** | `+(ctrl)` → PWM↓ | PWM↑ moves back hips **Right** | |


> ⚠️ **Critical Physical Ground Truth (validated 2026-08-17 / 2026-08-28):**
> - `FR_thigh` ---- PWM increase ---- leg go forward
> - `FL_thigh` ---- PWM increase ---- leg go backward
> - `BR_thigh` ---- PWM increase ---- leg go forward
> - `BL_thigh` ---- PWM increase ---- leg go backward
> - `Calf Left`: PWM increase = up (away from ground). `Calf Right`: PWM increase = down (toward ground).
> - `Front Hips`: PWM increase moves **both** front hips **Left**.
> - `Back Hips`: PWM increase moves **both** back hips **Right**.
> - These signs are asymmetric between front/back hips and left/right calves — any code that treats all hips or all calves as identical will produce net yaw torque.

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

| Run | Steps | Duration | Hz | Key Observations |
|-----|-------|----------|----|------------------|
| `pug_rl_20230302_210227.csv` | 749 | 24s | ~31 | First successful run; roll/pitch=0 (IMU bug) |
| `pug_rl_20230302_210447.csv` | 1200 | 34s | ~35 | Vel drift to +6.9 m/s (IMU bug propagating) |
| `pug_rl_20260717_192301.csv` | 1839 | 39s | ~49 | Best run; only 0.1% spikes; IMU still zeros |
| `pug_rl_20230302_211339.jsonl` | >2000 | 45s | ~50 | **14 crash events.** Policy asymmetrical limp. |
| `pug_rl_20230302_212621.jsonl` | >1000 | ~25s | ~50 | **Violent backflip.** Ghost Actuator Bug found. |
| `hardware_run_log/v3/pug_rl_20230302_215941.jsonl` | **1057** | **57s** | 30 | **First run with corrected sign conventions + default_joint_pos fix.** No falls. Twitching/turning only — root-caused to 3 new bugs (Bugs 9–11). |
| `hardware_run_log/v4/pug_rl_20230302_210927.jsonl` | **1722** | **95s** | 30 | **Deployment test.** Frequent recovery gate activations (~0.75s cycle) & foot dragging. Root-caused to Bugs 12–15 (see below). |
| `hardware_run_log/v5/` to `v8/` | — | — | 30 | Iterative telemetry mapping fixes: aligned safety clipping indices to type-ordered bounds. |
| `hardware_run_log/v9/` | — | — | 30 | **Rear Leg Mirror Fix:** Corrected 180° back leg inverse signs; back legs now provide symmetric thrust. |
| `hardware_run_log/v10/` | — | — | 30 | Validated symmetric stride, but severe nose-dive issues persisted. |
| `hardware_run_log/v11/` | — | — | — | **Chassis Stall:** Robot nosedived causing severe loop stalls (203ms). Front thighs jammed at PWM 795 collision boundary. |
| `hardware_run_log/v12/` | — | — | 30 | **Breakthrough run:** Removed double-dipped `FRONT_THIGH_OFFSET` & fixed `alpha` gait blending math. Front leg stall resolved; healthy stride proven. |
| `hardware_run_log/v13/` | — | — | 30 | **Calf Linkage Boost:** Added 2.0x CALF_RAD_TO_PWM multiplier to overcome mechanical dragging from the four-bar linkages. |
| `hardware_run_log/v23/` to `v27/` | — | — | 30 | **Explosive Startup:** Thighs swung wildly on boot. Lowered `HW_THIGH_SCALE` from 2.8 to 0.90, added 1s IMU settle time. |
| `hardware_run_log/v28/` to `v29/` | — | — | 30 | **Neutral Stance / EMA Bug:** Standup targeted physical neutral, but RL step 1 expected Isaac Lab offset (-0.15 rad). EMA artifact caused step-1 snap. Fixed. |
| `hardware_run_log/v30/` to `v39/` | — | — | 30 | Iterative gait and telemetry testing. |
| `hardware_run_log/v40_cpg_only/` | 100+ | — | 30 | **Recovery Loop & Desync Bug Fixed:** Root-caused infinite recovery loops caused by physically snagged legs. Added state-machine resets and smoothed EMA transitions. |
| `hardware_run_log/v41_cpg_only/` | 1300+ | — | 30 | **The 500 Delta Bug:** Found catastrophic math error in desync check triggering false-positive recoveries. |
| `hardware_run_log/v42_cpg_only/` | 740+ | — | 30 | **Gyro Threshold & Node Crash:** Fixed gyro thresholds causing false recoveries, and patched NameError causing torque loss. |
| `hardware_run_log/v43_cpg_only/` | — | — | 30 | **Rear Knee Contact Discovery:** Rear knees striking ground during stance; decoupled `BACK_CALF_AMP` from swing amplitude. |
| `hardware_run_log/v44_cpg_only/` | — | — | 30 | **Stable Open-Loop Trot & Walk:** First clean open-loop runs of both gaits using all validated hardware fixes. |
| `hardware_run_log/v45_cpg_only/` | — | — | 30 | **Duty Factor Alignment:** Eliminated flight phase by raising trot duty factor to 0.65; verified in open-loop. |
| `hardware_run_log/v46/` | 648 | 32.2s | 30 | **First RL Run (Run 35 policy):** VE frame dim mismatch fixed, obs_stats.npz extracted. OOD gyro (mean 30.7 rad/s) drove hip saturation at 49.5%/50.5%. No recovery gate events. |
| `hardware_run_log/v47/` | 768 | ~37s | 30 | **Spinning Exploit Detected:** Policy locked to `(1,-1,-1,1)` hip pattern >54% of steps. Robot circled continuously. Traced to weak `rew_scale_yaw_drift=-12.0`. |
| `hardware_run_log/v48/` | 753 | 36.1s | 30 | **Scale Clamping Test:** Halved THIGH/HIP_DELTA_SCALE. Spinning slowed but exploit persisted (53.1% sat). 5 recovery events. Hardware-side fix insufficient. |
| `hardware_run_log/v49/` | 1150 | **55.1s** | 30 | **First Real RL Walk:** Run 36 anti-spin policy. Recovery gate fired **10 episodes / 193 steps (14.4%)** — triggered by bus-chatter gyro saturation (±128 rad/s), not real falls (chassis upright throughout). vx_est=0.166 m/s (83% tracking). BR_cal/BL_cal stall events remain as next bottleneck. |
| `hardware_run_log/v50/` | 994 | 47.4s | 30 | **Hardware Mitigation Test:** Run 36 policy. Recovery gate fired **8 episodes / 148 steps (13.0%)** — same bus-chatter gyro artifact as v49, no real falls. Reduced THIGH_DELTA_SCALE (0.20) and HW_CALF_SCALE (0.85). Visual issues: FL opening too much (saturation) and BR bending too much (stall). Fixes queued for v51 and retraining. |
| `hardware_run_log/v51/` | — | — | 24 | **model_4000 First Deploy:** New retrained policy (Run 42.2). Robot still circled — lb/rb hip mean = −0.74/−0.90, rear hips stuck at −1.0. L/R asymmetry exploit survived retraining. |
| `hardware_run_log/v52/` | — | — | 24 | **Scale Clamping:** Lowered HIP/THIGH_DELTA_SCALE. Still circled; rear-right knee drag detected (`rb_calf` maxed at +0.634 rad). |
| `hardware_run_log/v53/` | — | — | 24 | **Runtime Hip Cap + Knee Fix:** ±0.65 rear-hip cap and rear calf boost reduced 1.65→1.30. Cap hit 0% saturation but mean stayed −0.74. Circling unchanged. Retraining required → `rew_yaw_drift=-30`, `rew_hip_asym=-1.0` added. |
| `hardware_run_log/v54/` | 1628 | 68s | 24 | **Bus Chatter Root-Caused:** 9 recovery events all triggered by `gyro_mag>80` from STM32 serial IMU crosstalk. Chassis physically stable throughout. Fix: 3-sample per-axis median filter (`_ingest_gyro()`) added to `pug_rl_node.py`. |
| `hardware_run_log/v55/` | 1213 | 50s | 24 | **Gyro Filter Working, New Root Cause:** 7 recovery events; `gyro_mag>200` = 0 occurrences. Recoveries triggered by servo desync gate: oscillatory hip saturation pattern (`lf=+1, rf=+1, lb=−0.79, rb=−0.79`). Hip cap extended to all 4 hips; rate-limiter added; desync threshold raised 120→150. |
| `hardware_run_log/v56/` | 1021 | 43s | 24 | **Hip Cap + Rate-Limiter Insufficient:** 6 recovery events, `pwm_delta>100` in 6.9% of steps. Policy has learned the oscillatory hip pattern as a stable attractor. **Retraining queued (Run 43):** hip-weighted L2 (`W=−0.25`) and hip action rate penalty (`W=−0.50`) added to `rospug_env.py`. |
| `hardware_run_log/v57/` | — | — | 30 | **Run 43 Policy Deploy:** Attempted to fix RF calf circling asymmetry. Asymmetry still persisted. |
| `hardware_run_log/v58/` to `v59/` | — | — | 30 | **8-dim Residual Control Failures:** Residual offset architecture caused persistent asymmetry and circling. Hardcoded calf/hip multipliers restricted policy learning. Decided to migrate to PMTG absolute amplitude control. |
| `hardware_run_log/v60/` | 963 | 35.7s | 30 | **PMTG 16-dim Absolute Amplitude:** First hardware run of new architecture. Excellent thigh symmetry (|LF-RB|=0.0034 rad) and zero circling! However, progressive gait degradation observed over 35s. |
| `hardware_run_log/v61/` | 705 | 23.5s | 30 | **Gait Degradation Root-Caused:** Found RF calf stuck at minimum limit (0.507 rad) for 25–50% of steps, dragging foot. Traced to `rew_action_diag_asym` explicitly ignoring calf. Added `calf_diag_diff` to penalty and queued fresh training. |
| `hardware_run_log/v62/` to `v67/` | ~1000 | ~40s | 30 | **GPO Beta Bug & Saturation Analysis:** Policy operated constantly at limits (100% saturation spikes, ~50% mean). Root-caused to a fragile RL iteration (`t`) math bug in `rospug_env.py` that caused Gompertz beta to jump to 1.0 instantly or pin at 0.1 depending on the Isaac Lab version. Fixed robustly. Added `rew_scale_joint_pos_err=-0.2` to explicitly penalise actuator tracking error. Retraining queued. |

### v3 Run Root Cause Analysis (`pug_rl_20230302_215941.jsonl`)

The v3 run ran for **57 seconds without falling**, a major improvement. However the robot twitched in place and rotated instead of walking forward. Deep JSONL telemetry analysis identified three root causes:

#### 🔴 Bug 9 — `vz` stuck at -1.5 m/s for entire run (gravity subtraction error)
```
vz_est: mean=-1.497  min=-1.500  max=-0.270
```
`vel_est.z` hit the -1.5 m/s clip ceiling at step 6 and **never recovered for 57 seconds**. The `remove_gravity()` function does not perfectly zero the vertical accelerometer component when the robot is stationary. The leaked signal integrates into a permanently saturated `vz`. The policy observed that it was in permanent free-fall for the entire run.  
**Fix:** Force `self._lin_vel[2] = 0.0` after every integration step. The robot walks on flat ground; vertical velocity is always meaningless and always corrupted.

#### 🔴 Bug 10 — Servo bus vibration coupling into IMU (gyro = 42 rad/s mean)
```
gyro_mag: mean=42.47 rad/s  max=151.76 rad/s
```
The STM32 mechanically vibrates from sending 30 Hz position commands to 12 bus servos. This vibration couples into the chassis-mounted IMU. The policy was trained in Isaac Lab where gyro rarely exceeds **5 rad/s**, but received **8–30× larger** values as its angular velocity observation. The result: the policy continuously panicked and saturated 54.8% of its outputs.  
**Fix:** Clamp gyro observation to `±15 rad/s` (`GYRO_CLIP`) before passing to the policy. Real body rotation during trot never exceeds this threshold; servo vibration does.

#### 🔴 Bug 11 — Systematic yaw torque bias (net left-spin = -1.07)
```
delta_hip[lf]: mean=-0.142   delta_hip[lb]: mean=-0.633
delta_hip[rf]: mean=+0.443   delta_hip[rb]: mean=-0.152
Net yaw torque (left - right): -1.07
```
Left hips averaged negative (backward), right hips averaged positive (forward). This is a continuous left-yaw command, confirmed as a secondary effect of bugs 9 & 10: corrupted observations caused the policy to compensate for phantom velocities with asymmetric hip forces. Expected to self-correct once observations are clean.

---

### v4 Run Root Cause Analysis & Hardware Fixes (`pug_rl_20230302_210927.jsonl`)

The v4 run recorded 95 seconds of operation but exhibited two critical failure modes: recovery gate cycling every ~0.75s (72 triggers in 95s) and foot dragging/slipping. JSONL telemetry and cross-codebase audit revealed four root causes and guided key hardware safety additions:

#### 🔴 Bug 12 — Residual IMU Velocity Error on Recovery Exit (Rapid Recovery Cycle)
```
Recovery exit vel_est: vx = +0.20 to +0.23 m/s (target cmd_vx = 0.005 m/s)
Mean time between recovery events: 0.75s
```
During a fall or recovery sequence, the chassis tumbles and IMU integration accumulates phantom horizontal velocity (`~0.20 m/s`). When recovery handed control back to RL, `_lin_vel` was not reset. The policy saw a velocity tracking error 40× larger than its target command, panicked, saturated outputs, and re-triggered recovery within 0.5s.  
**Fix:** Explicitly zero `self._lin_vel[:] = 0.0` inside `pug_rl_node.py` immediately upon recovery completion.

#### 🔴 Bug 13 — Duty Factor Ignored `gait_id` in Hardware CPG (Foot Dragging / Ground Slipping)
```
lf_calf cmd=0.0: 39.6% of steps
rf_calf cmd=0.0: 40.8% of steps
```
`_cpg_to_joints()` in `pug_rl_node.py` hardcoded `dynamic_duty_factor = max(0.40, min(0.75, 0.75 - 0.5 * abs(self.cmd_vx)))`, ignoring `gait_id`. This forced Trot (`gait_id=1`) to use Walk duty factor (~0.75), compressing the swing phase into a 25% window. The rectified calf formula `max(0.0, ...)` held calves at `0.0` (unfolded/straight) for 75% of the cycle, dragging feet along the ground.  
**Fix:** Restored gait-dependent duty factor calculation matching `rospug_env.py` (`0.50 - 0.25*v` for Trot, `0.75 - 0.375*v` for Walk).

#### 🔴 Bug 14 — Inverted Roll Compensation (`K_ROLL`) Sign
In `pug_rl_node.py`, left legs subtracted `K_ROLL * roll` (`-=`), whereas `rospug_env.py` added `0.8 * roll` (`+=`). When the robot rolled right, the hardware CPG pulled left legs *up*, fighting the RL policy's corrective down-press and causing severe lateral oscillation.  
**Fix:** Corrected `K_ROLL` signs in `_cpg_to_joints()` to match `rospug_env.py`.

#### 🛡️ Hardware Safety & Verification Enhancements
1. **Stand-Up Servo Verification:** Post-initialization standup sequence polls all 12 servos; node aborts with `FATAL` log if 0/12 servos report back, preventing open-loop operation on dead servos.
2. **Stuck-Servo Recovery Gate:** Integrated `pwm_delta` (command vs actual PWM) tracking into recovery gate. If any servo desyncs by >120 PWM for 2+ consecutive steps, recovery is automatically triggered.
3. **Gyro Recovery Threshold Tuning:** Lowered recovery gate threshold from 300 rad/s to **80 rad/s** to reliably catch tumbles while ignoring normal trot vibrations (~15 rad/s).

> **Critical findings from all runs:**
> 1. Original runs: `roll=0.0° pitch=0.0°`. The quaternion reconstruction fix has been applied.
> 2. Asymmetrical limp: patched via `W_ACTION_MAG` penalties and `±0.015m` CoM DR.
> 3. 100° servo hard limit + recovery gate added to prevent mechanical binding.
> 4. **Fake Joint Data:** Node used raw commands as encoder feedback → infinitely fast servo assumption. Fixed via first-order LPF actuator model (τ=0.04s).
> 5. **Actuator collection kinematics bug:** Wrong 180° mapping and `750` neutral. Rewritten.
> 6. **Ghost Actuator Bug:** 50% CPG amplitude scale-down caused policy saturation and backflips. Removed; policy retrained natively at `THIGH_AMP=0.125, CALF_AMP=0.36`.
> 7. **Backward walking:** All thigh signs inverted in URDF. Fixed in `_action_to_pwm`.
> 8. **Violent pitch:** Missing `default_joint_pos` offset in node — 0.15 rad front thigh error. Fixed.
> 9. **vz stuck at -1.5:** Gravity subtraction error on Z. Fixed by zeroing `lin_vel[2]`.
> 10. **Servo vibration in gyro:** Bus chatter = 42 rad/s mean. Fixed by 15 rad/s clip.
> 11. **Yaw bias:** Secondary effect of 9 & 10. Expected to resolve with clean obs.
> 12. **Residual IMU Vel on Recovery Exit:** Phantom velocity caused rapid 0.75s recovery cycles. Fixed by zeroing `lin_vel` on recovery exit.
> 13. **Duty Factor Ignored Gait ID:** Hardcoded 0.75 duty factor compressed trot swing phase, causing foot drag. Fixed with gait-dependent duty factor.
> 14. **Inverted `K_ROLL` Sign:** Inverted roll compensation fought RL policy during roll events. Fixed to match `rospug_env.py`.
> 15. **Open-Loop Servo Protection:** Added stand-up servo polling verification & stuck-servo `pwm_delta` recovery gate.
> 16. **Front Leg Chassis Stall (v11):** Double-dipped thigh offset pushed physical servo horns into the 23° chassis plastic (PWM 795). Fixed by relying strictly on CPG math (v12).
> 17. **Alpha Blending Misalignment:** Raw RL action `[-1, 1]` caused gait extrapolation. Remapped to `[0, 1]` to match Isaac Lab (v12).
> 18. **Four-Bar Calf Dragging:** Linear radian scaling under-actuated the physical calves. Applied 2.0x multiplier to overcome mechanical disadvantage (v13).

### v23-v29 Run Root Cause Analysis (Explosive Startup & Neutral Stance Mirage)

#### 🔴 Bug 23 — Explosive Thigh Swings on Startup
- **Observation (v23-v27):** The moment the RL loop started, the thighs swung violently, often triggering immediate recovery.
- **Root Cause:** `HW_THIGH_SCALE` was set to `2.8` (leftover from an older debugging phase). The base `THIGH_AMP` was `0.28 rad`, meaning the commanded amplitude was `0.28 * 2.8 = 0.784 rad` (~45°), causing massive leg swings that physically couldn't be executed at 2.0 Hz.
- **Fix:** Reduced `HW_THIGH_SCALE` back to a realistic `0.90`.

#### 🔴 Bug 24 — The Step-1 EMA Smoothing Artifact
- **Observation (v28-v29):** The robot stood up perfectly flat, but the moment the RL loop took over (Step 1), the legs "snapped", looking like a neutral stance error.
- **Root Cause:** The startup sequence `NEUTRAL_STAND` targeted `default_joint_pos` (which contains Isaac Lab's -0.15 rad thigh offset, sending thighs to PWM 664/336). However, the EMA smoothing array `_pwm_cmd_prev` was initialized to the *physical* zeros (700/300). On Step 1, the EMA algorithm blended the two, causing an instantaneous 20-PWM snap on the thighs before the policy even output an action.
- **Fix:** Seeded `_pwm_cmd_prev` dynamically using the exact `pwm_vals` sent during the standup write, completely eliminating the Step 1 discontinuity.

#### 💡 Hardware Insight — The Hip Encoder Offset "Mirage"
- **Observation (v29):** The telemetry log showed a constant error on the hips: commanded PWM was `500`, but `pwm_actual` was `~395` (FR) and `~595` (FL/BR). `pwm_delta` was perpetually ~100. It looked like the hips were failing to reach neutral.
- **Root Cause:** This is **not a tracking error**. Because the bus servo horns are press-fit onto splines during physical assembly, their mechanical center (flat stance) often doesn't perfectly align with the internal magnetic encoder's zero. Commanding `500` physically places the leg perfectly flat, but the encoder reads `395` due to this assembly rotation. 
- **Conclusion:** The commanded `500` neutral is physically correct. The constant ~100 delta is a harmless readback offset inherent to the hardware build. No fix required.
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
| **`default_joint_pos` offset added to node** — matches Isaac Lab `target_pos = ctrl + default` | ✅ Done |
| **K_PITCH hardcoded compensation removed** — policy handles pitch natively | ✅ Done |
| **PWM sign convention verified on hardware** — calves and front hips corrected | ✅ Done |
| **vz gravity leak fixed** — `lin_vel[2]` zeroed after integration | ✅ Done |
| **Gyro vibration clamped** — 42 rad/s servo bus noise → `±15 rad/s` clip in obs | ✅ Done |
| **Comprehensive JSONL telemetry** — per-servo PWM cmd/actual/delta/range, CPG phase, leg stance | ✅ Done |
| **PWM EMA smoothing filter** — α=0.65, 25ms τ, eliminates policy jitter at servo bus | ✅ Done |
| **Round-robin servo readback** — 1 servo/step, no control loop delay | ✅ Done |
| **v3 hardware run: 57s, no falls** — first run with full sign+offset corrections | ✅ Done |
| Create `pug_rl_hw.launch` single-command hardware launch | ✅ Done |
| **Sim-to-Real Bug Fix: Rear Leg Mirror Fix** — 180° back leg signs corrected | ✅ Done |
| **Sim-to-Real Bug Fix: Front Leg Chassis Stall** — double offset removed | ✅ Done |
| **Sim-to-Real Bug Fix: Alpha Blending** — `[-1, 1]` mapped to `[0, 1]` | ✅ Done |
| **Sim-to-Real Bug Fix: Removed 9-dim Alpha Blend** — Synced node with Isaac Lab 8-dim Pure Trot architecture | ✅ Done |
| **Sim-to-Real Bug Fix: Calf Linkage Boost** — 2.0x PWM scaling multiplier applied | ✅ Done |
| **Sim-to-Real Bug Fix: Rear Stance Depth (v43)** — decoupled rear stance depth from swing amplitude | ✅ Done |
| **Sim-to-Real Bug Fix: Duty Factor Alignment (v45)** — eliminated flight phase by raising trot duty factor | ✅ Done |
| Re-run Actuator Data Collection with fixed kinematics mapping | ✅ Done |
| **`collect_actuator_data.py` kinematics fixed** — cubic polynomials match `_action_to_pwm` exactly | ✅ Done |
| **`collect_actuator_data.py --convert-jsonl`** — converts hardware JSONL logs to ActuatorNet dataset | ✅ Done |
| **Actuator dataset collected** — 9,042 steps (7,200 active sweeps + 979 trot + 863 walk) in `actuator_data/final_dataset/` | ✅ Done |
| Retrain Actuator-Net on final dataset (all 3 combined files) | ✅ Done |
| Retrain RL Policy (Stage 2) in Isaac Lab with corrected CALF_AMP=0.90 + ActuatorNet | ✅ Done |
| **Sim-to-Real Bug Fix: GPO Beta Math Fix** — robust RL iteration calculation to prevent beta schedule collapse | ✅ Done |
| **Sim-to-Real Bug Fix: Joint Pos Error Penalty** — explicit actuator tracking penalty (`rew_scale_joint_pos_err`) | ✅ Done |
| **Migration to 16-dim absolute PMTG architecture** — replaced 8-dim residual offsets to resolve circling | ✅ Done |
| **Sim-to-Real Bug Fix: Calf Diagonal Asymmetry** — `calf_diag_diff` added to penalty | ✅ Done |
| Retrain at 50 Hz (match Jetson actual throughput) | 🔲 Next |
| Add orientation noise domain randomisation to `pug_env.py` | 🔲 Next |
| Validate IMU quaternion fix on hardware (verify non-zero roll/pitch in logs) | ✅ Done |
| Loaded actuator dynamics (Tests 6, 7 on ground) | 🔲 Next |
| SYNLOCO-VE — integrate VE into ROS deployment node | 🔲 Next |
| Investigate IMU Y-axis anomalous accel bias (+0.589 m/s²) and gyro noise | 🔲 Next |
| Retrain with mixed heading/lateral commands to fix zero-variance `vy`/`yaw` in `obs_stats.npz` | 🔲 Next |
| **M1 Open-Loop Tracking Experiment** — Global cubic MAE **0.666°** vs 32.4° linear (97.9% improvement) across all 4 calves | ✅ Done |
| **M6 (Ablation study)** — Full hardware study (backlash, bandwidth, latency) to justify degradation hierarchy | 🔲 Next |
| **M8 (Recovery gate tilt check)** — Manually tilt robot to confirm recovery gate logs trigger | 🔲 Next |
| **M10 (Continuous tracking)** — Dense hysteresis loop plotting for four-bar linkages | 🔲 Next |
| **Retrain RL Policy** — Full retrain with `rew_scale_joint_pos_err = -0.2` | 🔲 Next |
---

---

## Migration to Isaac Sim / Isaac Lab

> **Decision date:** 29 August 2026  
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

### What Changed During Isaac Lab Migration

While the core CPG and RL algorithms remain, several key architectural simplifications were made during the migration to improve sim-to-real transfer:

| Component | Status |
|---|---|
| **CPG-RL Policy Architecture** | ✅ Unchanged — Coupled Hopf 12-oscillator CPG network |
| **LSTM Policy** | ✅ Unchanged — `LSTM(512) → FC(256) → FC(128)` brain (though MLP is the current focus) |
| **Action Space** | 🔄 **Changed (9D → 8D)** — Gait blending weight $\alpha$ removed. Uses 8× joint amplitude deltas. |
| **Gait Configuration** | 🔄 **Changed** — Walk oscillator removed. Trains exclusively on pure **Trot** to eliminate blend-state instability. |
| **Actuator Model** | 🔄 **Changed** — Replaced naive first-order filter with **ActuatorNetMLP** trained on Jetson telemetry. |
| **Observation Space** | 🔄 **Changed (53D → 52D)** — `prev_action` is now 8-dim due to the removal of gait blending. |
| **Hardware Deployment** | ✅ Unchanged — Jetson Nano, `pug_rl_node.py`, ~20-25 Hz |
| **Reward Function Structure** | ✅ Migrated — same core terms, recalibrated weights for Isaac Lab (added GPO bounding). |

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
| **PMTG architecture**: RL policy modulates CPG setpoints rather than raw joint angles | 8-dim action space modulates `Δthigh_amp` and `Δhip_amp` on top of the Hopf CPG prior (originally 9-dim with blending) |
| **Residual action formulation**: policy outputs *deltas* on CPG parameters | `curr_thigh_amp = base_amp + action[i]`, clamped to safe range |
| **MLP policy is competitive and latency-robust** for flat-terrain locomotion | `MlpPolicy` in `train_ppo.py` — MLP baseline phases 2–8 |
| **LSTM policy has better energy efficiency and velocity tracking** | `MlpLstmPolicy` in `train_lstm.py` — LSTM(512)→FC(256)→FC(128), `DummyVecEnv` |
| **LSTM is catastrophically sensitive to latency distribution shift** | `DR_LATENCY_RANGE` locked to empirical 17–31 ms; never widen arbitrarily |
| **CPG warm-start**: initialising from a working CPG prior prevents degenerate standing solutions | Training starts from a working Trot CPG |
| **Reward shaping**: exponential velocity tracking (`exp(-err²/σ)`) is smoother than L2 in early training | `r_lin = exp(-‖err‖² / 0.15)` — σ tuned per phase |

---

## Hardware Deployment Logs & Analysis

The physical hardware runs are documented in `hardware_run_log/`. We have iteratively debugged multiple sim-to-real and hardware-specific infrastructure issues:

### v12: Four-Bar Linkage Dampening
- **Observation:** Calves were dragging instead of lifting cleanly during swing.
- **Root Cause:** The `CALF_AMP` sent an expected span of ~70 PWM to the calf servos. However, the physical four-bar linkage has a non-linear mechanical advantage that severely dampens linear servo rotation. 
- **Fix:** Experimentally boosted the calf PWM output by introducing a 2.0x multiplier (`CALF_RAD_TO_PWM = RAD_TO_PWM * 2.0`) in `_action_to_pwm`.

### v13: UART Saturation & Recovery Blackouts
- **Observation:** Stand-up verification failed 100% of the time. The robot fell without triggering recovery in certain cases.
- **Root Cause 1 (Stand-up & Telemetry):** The servo readback was falsely diagnosed as a hardware limitation (UART saturation). A standalone timing diagnostic revealed 100% readback success at 0.0ms delay. The actual bug was twofold in the software: 1) Calling a non-existent SDK method (`bus_servo_get_position` instead of `bus_servo_read_position`), and 2) The SDK correctly returns a list `[501]`, which threw a `TypeError` when passed to `int()`. A silent `except Exception: pass` swallowed the crashes, making the servos appear unresponsive.
- **Fix 1:** Corrected SDK method calls, implemented `int(actual[0])`, and added explicit `rospy.logwarn` exceptions. True physical joint states are now successfully streamed into `_servo_actual_pwm`.
- **Root Cause 2 (Recovery):** The recovery gate had a 1.0s cooldown that blocked re-entry even during catastrophic falls (e.g., 42° roll), creating a blind spot.
- **Fix 2:** Implemented magnitude-aware cooldown bypass (`abs(roll) > 40°` or `abs(pitch) > 35°`) and added dedicated `recovery_mode: True` JSONL telemetry logging.

### v14: The Step-10 Nosedive (Geometric Offset Issue)
- **Observation:** The robot nosedived immediately after completing its first stride (Step 10). The front legs barely moved.
- **Root Cause:** `HW_THIGH_SCALE` was dead code, leaving `THIGH_AMP` at a tiny `0.125 rad` (7.2°). The `FRONT_THIGH_OFFSET = 0.15 rad` is applied inside the CPG formula. At stance, `ctrl = -1 * (-0.125 + 0.15) = -0.025 rad`. The 0.15 rad offset was geometrically overpowering the CPG amplitude, preventing the front legs from lifting or swinging forward under weight.
- **Fix:** Fixed the dead code to properly apply `HW_THIGH_SCALE` and increased it from `0.5` to `0.8`, raising `THIGH_AMP` to `0.20 rad` (11.5°).

### v15: Servo Clip vs Physical Geometry
- **Observation:** Front legs still barely lifted.
- **Root Cause 1:** Even at `THIGH_AMP = 0.20 rad`, the `0.15 rad` offset consumed 75% of the stance retraction.
- **Root Cause 2:** The safety clipping in `_action_to_pwm` was a generic symmetric `±417 PWM` from center. The physical servos have highly asymmetric limits (e.g., FL_thigh physical forward limit is `+185 PWM`, backward is `-470 PWM`). 
- **Fix:** 
  1. Increased `HW_THIGH_SCALE` to `1.4` (`THIGH_AMP = 0.35 rad`, ~20°). With the 0.15 offset, this provides 0.20 rad of net stance retraction, finally ensuring the front legs can swing forward past neutral and lift under load. This is safe as it uses about 45% of the physical forward thigh range.
  2. Replaced symmetric clipping with per-servo hard limits derived directly from the `12-Servo Calibrator` data, minus a 30 PWM safety buffer on all sides to prevent mechanical jamming:

| Servo | Physical Range | Safe Range (±30 buffer) |
|---|---|---|
| FL_thigh | [230, 885] | **[260, 855]** |
| FR_thigh | [100, 800] | **[130, 770]** |
| BL_thigh | [210, 800] | **[240, 770]** |
| BR_thigh | [0, 790] | **[30, 760]** |
| FL_calf | [340, 690] | **[370, 660]** |
| FR_calf | [310, 720] | **[340, 690]** |
| FL_hip | [295, 580] | **[325, 550]** |
| FR_hip | [410, 685] | **[440, 655]** |
| BL_hip | [435, 685] | **[465, 655]** |
| BR_hip | [300, 580] | **[330, 550]** |
| BL_calf | [325, 650] | **[355, 620]** |
| BR_calf | [315, 680] | **[345, 650]** |

### v16 & v17: The Amplitude Illusion and Blind Policy
- **Observation:** In v16, despite setting `HW_THIGH_SCALE = 1.4` (intending 0.35 rad), the front-left leg still dragged (span of 84 PWM, matching 0.175 rad). In v17, amplitude was fixed but the robot consistently moved backward.
- **Root Cause 1 (Amplitude):** A stale comment misled the calculation; the base `THIGH_AMP` from `visualize_gaits.py` was `0.125 rad`, not `0.25 rad`. 1.4 scale produced 0.175 rad.
- **Root Cause 2 (Velocity Error):** From a v6 fix, the forward velocity estimate (`vel_x`) was hardcoded to `0.0` to combat IMU gravity leak. With `cmd_vx = 0.2`, the policy received a constant maximum velocity error. It reacted by saturating the thigh amplitude modulation (`delta_thigh = -0.98`), inadvertently inverting the leg swing direction and pushing the robot backward.
- **Fix:** 
  1. Updated `HW_THIGH_SCALE = 2.8` (0.125 * 2.8 = 0.35 rad).
  2. Substituted `cmd_vx` as a proxy for `vel_x` observation instead of 0.0, zeroing out the perceived velocity error and stabilizing policy outputs.

### v18: Phase Blindness (Observation Space Scrambling)
- **Observation:** `vel_x` proxy successfully stabilized the policy deltas, yet the robot still locomoted backward.
- **Root Cause:** A massive sim-to-real gap in the observation space. The hardware implementation of the CPG phase inputs (`obs[45:53]`) was interleaving `[sin_LF, cos_LF, sin_LB, cos_LB, ...]` using raw `y` and `x` CPG state variables. The Isaac Lab policy was trained on a contiguous block of sines followed by cosines `[sin_LF, sin_LB, ... cos_LF, cos_LB, ...]` normalized to the unit circle via `sin(atan2(y, x))`. The policy was completely blind to the actual CPG phase.
- **Fix:** Rewrote the phase observation builder in `pug_rl_node.py` to match the exact sorting and `atan2` normalization of the Isaac Lab environment.

### v19-v21: The Great Mapping Inversion & Hardware Characterisation
- **Observation:** In v19-v21, despite having perfect CPG phases, stable velocity observation, and scaled amplitudes, the robot STILL stubbornly moved backward, and the legs were actively fighting each other (two pushing forward, two dragging backward).
- **Root Cause 1 (PWM Sign Inversion):** A catastrophic sim-to-real mapping inversion in `pug_rl_node.py`. Initially, we thought back-legs were inverted. However, full-leg physical characterisation (Test 13) revealed that the **right-side servos (FR, BR) are inverted-mount** (angle increases with PWM), while the **left-side servos (FL, BL) are normal-mount** (angle decreases with PWM). By applying `-(ctrl)` generically or assuming front/back splits, the hardware was executing the stance phase in the exact opposite direction for half the legs, causing the robot to fight its own gait!
- **Root Cause 2 (Hardware Limitations):** The `bench_hardware_limits.py` characterisation (`hw_characterisation.json`) revealed two major mechanical constraints:
  - **Four-Bar Linkage Non-Linearity:** The physical calf linkage severely distorts linear servo rotation. Moving from PWM 600 to 700 produces *double* the rotation (47°) compared to moving from 400 to 500 (22°). This physically dampens motion at the limits. 
    - **Fix (Cubic Polynomial Regression):** Instead of simple linear multipliers or discrete lookup tables, we derived mathematically continuous continuous formulas for each leg by performing an **Ordinary Least Squares (OLS) 3rd-degree polynomial regression** on the Test 13 data. 
    - A cubic polynomial (`Angle = A*PWM^3 + B*PWM^2 + C*PWM + D`) perfectly models the "S-curve" of a four-bar linkage. 
    - The `numpy.polyfit` solver produced formulas with a maximum worst-case error of **2.3°**, which is swallowed entirely by the mechanical slop (3-5°), making these formulas practically perfect representations of the hardware for Isaac Lab.
  - **Linkage Hysteresis:** Measured at 3-5° of pure mechanical slop at the calf output. The policy must learn to bridge this deadband during leg sweep reversals.
  - **Slew-Rate Limiting:** While the servos can oscillate at ~5.5 Hz for small sine waves (Bode plot), they hit a severe slew-rate limit of **~2.94 Hz** for sudden step responses (Thigh). The robot literally cannot physically execute the high-frequency gait commands emitted by the simulated policy.
- **Root Cause 3 (Deployment Sync):** The user was pushing changes via `git push`, but `src/` was in `.gitignore`. The Jetson Nano never received the updated Python nodes.
- **Fix:** 
  1. Rewrote `_action_to_pwm` to exactly match Isaac Lab signs (`+(ctrl)` for FL/FR thigh, `-(ctrl)` for BL/BR).
  2. Integrated the hard physical bounds (Safe Range table) into `bench_hardware_limits.py` to safely test hardware without crushing the chassis.
  3. Enforced manual `scp` copy of ignored files to the Jetson Nano.

### v22: The Readback Mirage & DESYNC Validation
- **Observation:** In prior versions (including v13), we assumed the half-duplex UART bus was mechanically saturated by the 200 Hz IMU thread, causing all servo position readbacks to drop. `pwm_actual` was completely empty in all telemetry logs.
- **Root Cause (The TypeError Bug):** A standalone readback script (run during v22 debugging) revealed 12/12 servos responding perfectly with a 0.0ms turnaround delay. The UART bus was never saturated. Instead:
  1. The code called an invalid SDK method (`bus_servo_get_position` instead of `bus_servo_read_position`).
  2. Even when corrected, the SDK returned a Python List (e.g., `[501]`). Casting a list to an integer (`int(actual)`) threw a `TypeError`.
  3. A silent `except Exception: pass` swallowed both errors, forcing the system to silently skip readback.
- **Fix:** 
  1. Corrected SDK methods to `bus_servo_read_position` and extracted the integer safely via `int(actual[0])`. 
  2. Removed silent exception swallowing, replacing it with `rospy.logwarn_throttle`.
  3. **Validation:** Hardware deployment v22 successfully populated `pwm_actual` for all servos. Furthermore, the `DESYNC` tripwire successfully fired and triggered the Recovery Gate when a leg physically stalled (`cmd=500, actual=626`) after a fall, confirming our servo-saving safety mechanisms finally work.
### Derivation of Continuous Kinematic Formulas (Cubic Regression)
To properly map the non-linear "S-curve" geometric output of the mechanical four-bar linkage, we derived a continuous formula for each calf servo using **Ordinary Least Squares (OLS) Polynomial Regression**.

1. **The Data:** We swept all 4 calves (Test 13), measuring exactly how many degrees the output link moved for every 50-PWM increment.
2. **The Model:** A standard servo is linear ($y = mx + b$). But a four-bar linkage compresses motion at its folding limits. A **3rd-degree (cubic) polynomial** ($Angle = A\cdot x^3 + B\cdot x^2 + C\cdot x + D$) mathematically captures this S-curve perfectly.
3. **The Solver:** We fed the arrays into `numpy.polyfit(pwm, deg, 3)` to generate forward formulas (PWM → Angle), and `numpy.polyfit(deg, pwm, 3)` to generate inverse formulas (Angle → PWM).
4. **Validation:** The resulting formulas have a mean error of ~1.0° and an absolute maximum worst-case error of **2.3°**. Since the physical linkages themselves have **3° to 5° of mechanical slop (hysteresis)**, this 2.3° algorithmic error is entirely absorbed by the physical mechanics—making the cubic formulas practically perfect for continuous RL control.

### Exact Forward Formulas (PWM → Angle)
Below are the exact continuous cubic formulas ($Angle = A \cdot x^3 + B \cdot x^2 + C \cdot x + D$) used to convert PWM to degrees:

*   **Front-Left (FL) - Descending**
    `Angle = (7.368486e-07)*PWM^3 + (-1.127833e-03)*PWM^2 + (3.029763e-01)*PWM + 118.9957`
*   **Front-Right (FR) - Ascending (Inverted)**
    `Angle = (-5.544683e-07)*PWM^3 + (9.050995e-04)*PWM^2 + (-2.057977e-01)*PWM + 26.58375`
*   **Back-Left (BL) - Descending**
    `Angle = (-2.402947e-06)*PWM^3 + (3.438906e-03)*PWM^2 + (-1.882959e+00)*PWM + 464.5145`
*   **Back-Right (BR) - Ascending (Inverted)**
    `Angle = (5.895320e-07)*PWM^3 + (-9.701379e-04)*PWM^2 + (7.876609e-01)*PWM - 143.3346`

### Exact Inverse Formulas (Angle → PWM)
By fitting the cubic polynomial inversely (`x=Angle, y=PWM`), we avoid computationally heavy cubic-root algebra during deployment while keeping error under 2°. These are used by the hardware driver to translate neural network angles into servo pulses:

*   **Front-Left (FL) - Descending**
    `PWM = (-1.692589e-04)*Angle^3 + (3.957528e-02)*Angle^2 + (-6.740575e+00)*Angle + 874.9579`
*   **Front-Right (FR) - Ascending (Inverted)**
    `PWM = (1.072350e-04)*Angle^3 + (-3.004986e-02)*Angle^2 + (6.277253e+00)*Angle + 133.0520`
*   **Back-Left (BL) - Descending**
    `PWM = (4.259231e-04)*Angle^3 + (-1.121981e-01)*Angle^2 + (5.751157e+00)*Angle + 549.7928`
*   **Back-Right (BR) - Ascending (Inverted)**
    `PWM = (-1.361909e-04)*Angle^3 + (3.621880e-02)*Angle^2 + (6.956334e-01)*Angle + 276.7853`

### v23: The Great Kinematic Inversion & Rear Linkage Discoveries
During open-loop CPG visualization (`visualize_gaits.py`), several profound kinematic mismatches were discovered that explained prior hardware limping and RL instability. These findings directly affect how we shape RL rewards going forward:

1. **The Stance Hold Fix (The "Sinking" Bug):** 
   Previously, the CPG control formula `max(0, swing_signal - offset)` clamped the output to `0.0` during the "stance" half-cycle. Because the legs received zero torque when they were supposed to be supporting the body, the robot simply sank through the floor under its own weight (or required the RL policy to independently invent stance support). 
   *Fix:* Added an active stance hold command (`cs * -calf_offset_leg`) during the off-cycle so the legs actively push down to maintain body height.

2. **Rear Linkage Discrepancy (`BACK_CALF_AMP`):** 
   Physical testing in MuJoCo revealed that the rear four-bar linkages have roughly **half the vertical lift efficiency** of the front legs per degree of servo rotation. To achieve a symmetrical gait, the rear calves require significantly higher amplitude than the front. 
   *Fix:* Decoupled the calf amplitudes. Trot now uses `CALF_AMP = 0.90` and `BACK_CALF_AMP = 1.65`. 
   *RL Implication:* The RL action scale for the rear calves must be allowed to go higher, or the reward kernel for rear foot clearance must be relaxed compared to the front.

3. **Walk Gait Phase Alignment (The "Limping" Bug):** 
   The original Walk gait phase sequence seeded `LF=0` and `RF=\pi`. Because the mechanical linkages on the left and right sides are mirrored (and thus have opposite `THIGH_SIGN` definitions), both front legs were mathematically commanded to swing backward simultaneously. This created a lateral oscillation rather than a forward walk.
   *Fix:* Transitioned to a true lateral sequence: `RF=0, LB=\pi/2, LF=\pi, RB=3\pi/2`.

4. **Duty Factor Variations & Startup Jolt:** 
   Walk and Trot require different parameters. Trot (2 swinging legs) operates best at `duty_factor=0.65`, while Walk (1 swinging leg) requires `duty_factor=0.75` for stability (these were later finalised in v45 as 0.60-0.65 for trot and 0.70-0.75 for walk). Walk also required dropping `BACK_CALF_AMP` to `0.90` to prevent excessive pitch/roll. Additionally, a 1.5-second cubic smooth-step ramp-up was added to prevent aggressive destabilizing jolts at startup.

5. **Base Mass Correction:**
   The `base_link` mass in `pug_scene.xml` was corrected to `0.965 kg` to accurately bring the total robot mass to `1.637 kg`, perfectly matching the physical hardware's weighed mass.

### v24–v39: Iterative Testing & Startup Fixes
This block of intermediate test runs focused heavily on mitigating violent hardware transients that occurred exactly at `Step 1` when the RL policy engaged:
1. **Explosive Startup (v24–v27):** The initial `HW_THIGH_SCALE` was set too high (2.8x), causing the thighs to swing violently and trigger immediate fall recoveries the moment the node launched. This was corrected by reducing the scale to 0.90 and adding a 1-second IMU settle buffer.
2. **The Neutral Stance Mirage (v28–v29):** The robot would stand up perfectly into a mechanical neutral stance (PWM 500), but Isaac Lab expected the thighs to rest at a `-0.15 rad` offset. Because the node's EMA filter started at `500` instead of the offset position, Step 1 would violently snap the legs into place. This was fixed by correctly pre-seeding the EMA filter with the RL baseline offsets.
Runs `v30` through `v39` consisted of iterative testing of the CPG open-loop performance and IMU noise thresholds before uncovering the recovery loop bugs in `v40`.


### v40: The Persistent Recovery Loop Bug & State Reset Fix
During run v40 (`pug_rl_20230302_211647.jsonl`), the robot exhibited a repeating failure pattern where it would take a few steps, suddenly fold into the recovery pose (`NEUTRAL_STAND`), stand back up, take a few more steps, and fold again (19 distinct recovery episodes).

1. **The Post-Recovery Jerk (EMA Smoothing Fix):**
   * **Root Cause:** When the `_recovery_gate` triggered (e.g. from a fall or servo desync), it commanded the `NEUTRAL_STAND` to stabilize the chassis. However, it failed to update the EMA (Exponential Moving Average) filter seed (`self._pwm_cmd_prev`). When the robot exited recovery and the RL policy resumed, it instantly attempted to command the previous full-stride walking pose. Because the EMA filter was still anchored to the walking pose rather than the folded recovery pose, the robot experienced a violent 200+ PWM step jump in a single 33ms frame. This violently jerked the robot into the air, causing it to tumble and re-trigger recovery.
   * **Fix:** Updated `_pwm_cmd_prev` dynamically to the exact recovery pose (`NEUTRAL_STAND`) right before exiting recovery, forcing the EMA filter to smoothly interpolate from the folded pose to the walking pose.

2. **The "Stuck in Recovery" Loop (State Machine Reset):**
   * **Root Cause:** The startup sequence is gated by `_prepos_step` (wait 1s) and `_startup_ramp_step` (slowly scale CPG amplitude from 0 to 100% over 2s). When a recovery event occurred mid-stride, these state machine counters were NOT reset. Upon exiting recovery, the robot jumped directly to 100% CPG amplitude, destabilizing the chassis instantly. Furthermore, if a user restarted the node after a crash without lifting the robot, the robot's physical weight trapped its legs. The safety `servo_desync` gate would detect the stall, trigger recovery, wait for stability, exit recovery, and immediately command a 100% CPG stride, stalling the trapped legs again and infinitely looping the recovery gate.
   * **Fix:** Modified `_recovery_gate` to explicitly reset `_prepos_step = 0` and `_startup_ramp_step = 0` upon activation. After any recovery event, the robot now safely performs a 1-second cold-start hold, followed by a gentle 2-second amplitude ramp.

3. **Gait Smoothing & Gyro Thresholds:**
   * **Root Cause:** Step 52 falsely triggered a recovery because the angular velocity hit `12.05 rad/s` (barely over the hardcoded 12.0 threshold) due to standard walking jitter. Additionally, the transition between walk and trot gaits (the `alpha` parameter) caused slight jerkiness.
   * **Fix:** Exposed `recovery_gyro_thresh` in `pug_rl_hw.launch` and increased it from `12.0` to `20.0 rad/s` to prevent false positives from normal servo vibrations. Increased `alpha_ema_tau` from `0.85` to `0.95`, widening the gait-blending smoothing window from ~3 steps to ~6 steps.

### v41: The 500 Delta Bug
During run v41, despite all resets being properly configured, the robot entered recovery mode repeatedly (e.g. 292 recoveries in 1343 steps).
* **Root Cause:** A fatal mathematical flaw existed in the `servo_desync` safety check. The formula was: `delta = abs((actual - base_offset) - cmd_pwm)`. Because both `actual` and `cmd_pwm` were absolute servo positions (~500), subtracting the `base_offset` (~500) artificially deflated the actual reading, producing an artificial `delta` of ~500. This guaranteed a false-positive desync trigger (threshold > 120) on every step with valid servo readbacks.
* **Fix:** Corrected the tracking error formula to `delta = abs(actual - cmd_pwm)`.

### v42: The Torque Loss & Gyro Threshold False Positive
During run v42, the robot successfully bypassed the desync loop but falsely entered recovery due to hitting ~45-50 rad/s gyro readings. Worse, the servos completely lost torque upon entering recovery.
* **Root Cause 1 (False Positive Gyro Limit):** The `recovery_gyro_thresh` parameter name was typoed in the launch file, causing the python node to enforce a default `200.0` limit. Upon fixing the typo, the node enforced the `40.0` limit from the launch file. Since normal trot vibrations reach 45-50 rad/s, it falsely triggered tumbling recoveries constantly.
* **Root Cause 2 (Node Crash):** During the v41 bugfix, the variable `base_offset` was accidentally deleted from the desync logic but remained in a `rospy.logwarn` statement. When recovery mode engaged, this triggered a `NameError`, crashing the ROS node, terminating the serial stream, and forcing the servos to release all torque.
* **Fix:** Restored `base_offset` to fix the `NameError`, and explicitly raised `recovery_gyro_thresh` to `200.0` to properly ignore bus vibration chatter.

### v43: Rear Knee Ground Contact Discovery
During `v43_cpg_only`, it was visually confirmed that the rear legs were dragging and the rear **knees were striking the ground** during the stance phase.
* **Root Cause:** The rear calf amplitude was scaled to 1.65 rad for swing clearance, but this high amplitude was directly coupled to the stance depth formula. The leg consequently drove too deep during stance, forcing the rear knees into the floor.
* **Fix:** The stance depth limit for rear legs was decoupled from the swing amplitude. The rear stance depth is now capped at `CALF_AMP` (0.90 rad, the front-leg equivalent), preventing ground contact during stance while preserving the high-clearance swing. This fix was applied to both `pug_rl_node.py` (hardware) and `rospug_env.py` (simulation).

### v44: Stable Open-Loop Trot & Walk Logs
`v44_cpg_only` contains the first clean, stable open-loop runs of both trot and walk gaits using all validated hardware fixes:
* **Trot (`trot.jsonl`):** 1,158 steps, 48 seconds of stable trotting.
* **Walk (`walk.jsonl`):** 1,044 steps, 43 seconds of stable walking.
* **Observed Behaviour:** A consistent **left drift** was observed during both gaits. This is an expected open-loop artefact caused by physical hardware asymmetries (linkage tolerances, mass distribution). This drift is explicitly the problem the RL closed-loop policy is designed to correct via learned asymmetric `delta_hip` / `delta_thigh` actions.
* **Data Reuse:** Both logs were converted via `collect_actuator_data.py --convert-jsonl` and added to `actuator_data/final_dataset/` as ground-locomotion data for Actuator-Net training.

### v45: Sim-to-Real Duty Factor Alignment (Flight Phase Removal)
`v45_cpg_only` contains open-loop logs (Trot: 27s, Walk: 33s) verifying the critical `dynamic_duty_factor` alignment fix.
* **Root Cause:** In earlier versions, trot duty factor was set to `0.40–0.50`, mathematically commanding a 10–20% flight phase. Physical servos low-pass filter this out, but Isaac Lab executes it flawlessly, causing the 1.6kg robot to drop 7cm out of the air mid-stride and collapse.
* **Fix:** `pug_rl_node.py` duty factors were raised to `0.60–0.65` (trot) and `0.70–0.75` (walk) to match `rospug_env.py`, ensuring ≥2 feet are grounded at all times. These logs confirm the physical robot still trots smoothly under the grounded parameters, guaranteeing 1:1 kinematic alignment.

### v46: Dimension Mismatch & OOD Observations
Run `v46` represented the initial deployment of the Stage 2 Domain Randomization policy (`model_7000.pt` from Run 35) to the Jetson Nano.
* **Dimension Crash:** The node initially crashed because older policies used a 53D observation space and 9D action space, but the new Trot-only policy uses a 52D observation space and 8D action space. The `pug_rl_node.py` buffers were refactored.
* **Missing Normalization:** The `obs_stats.npz` file containing the running mean and variance from the training environment was missing. Un-normalized raw observations caused the policy to operate completely Out-Of-Distribution (OOD), instantly saturating its outputs to chaotic, maximum-magnitude actions (±1.0).

### v47: The Spinning Exploit Discovery
Run `v47` deployed the policy with the corrected `obs_stats.npz` normalizer.
* **Observed Behaviour:** The robot consistently drifted in circles instead of walking straight.
* **Root Cause:** Telemetry revealed the action output was permanently locked to `[-1, 1, 1, 1, 1, -1, -1, 1]`. The policy discovered that spinning rapidly in place yields a massive continuous `foot_clearance` and `foot_height` reward (because the legs swing very quickly). The training penalty for yaw drift (`rew_scale_yaw_drift = -12.0`) was too weak to offset this, causing the policy to settle into this reward-hacking local optimum.

### v48: Action Clamping & Loop Latency Bottlenecks
Run `v48` tested hardware-side mitigations for the spinning exploit. `THIGH_DELTA_SCALE` (0.25 → 0.125) and `HIP_DELTA_SCALE` (0.35 → 0.175) were halved to restrict the physical range of the exploit and keep the CPG as the dominant signal.
* **Mitigation Results:** The robot spun slower (max gyro 42 rad/s instead of 100+ rad/s), but the policy still intentionally commanded the spinning exploit (>53% action saturation). Consequently, the destabilized forward thrust caused a fall roughly every 5-6 seconds (130-150 steps).
* **Control Loop Latency:** Telemetry analysis revealed the median control step interval was `0.040s` (25 Hz), falling 17% short of the 30 Hz target. This is caused by synchronous JSON logging and serial readbacks blocking the control loop on the Jetson Nano.
* **Conclusion:** The policy is structurally stuck in a local optimum. Hardware clamping is insufficient to correct the learned exploit.

### v49: First Clean RL Run — Anti-Spin Retrain (Run 36, Stage 0)
Run `v49` deployed the **Run 36** policy (`2026-09-03_15-24-57/model_3500.pt`), trained from scratch with `rew_scale_yaw_drift = -30.0` (up from -12.0) and `DR_STAGE = 0`.
* **Key Outcome:** ⚠️ **Recovery gate fired 10 times (193 steps, 14.4% of run)** — each episode triggered by STM32 bus-chatter saturating the raw gyro to ±128 rad/s, not a real fall. The chassis remained upright throughout (roll/pitch returned to ~1° within 2 steps after every episode). **No real falls** over 55.1 seconds. The spinning exploit was fully eliminated.
* **Velocity Tracking:** `vel_est_x` mean = **+0.166 m/s** against a target of 0.20 m/s (83% efficiency). No lateral drift.
* **Action Pattern:** The constant `(1, -1, -1, 1)` hip pattern (dominant >54% in v47/v48) dropped to 3.7% of steps. The policy learned a near-symmetric gait, with mean delta_hip `[+0.57, -0.55, -0.62, +0.69]`.
* **Saturation:** 63.8% of steps had saturation ≥ 0.5 (policy near the edge of its action range), but full saturation across all 8 dims was only 0.3%.
* **⚠️ Rear Calf Servo Stall:** ID 9 (BR_cal) and ID 12 (BL_cal) show serious tracking failures. BR_cal had 24 stall events (max 12 consecutive), with 42.3% of steps lagging >5°. BL_cal had 11 stall events and 32.1% lag. All other servos are acceptable. Likely caused by large `BACK_CALF_AMP` combined with the 25 Hz bus ceiling.
* **Control Loop:** Achieved ~20.9 Hz (median 40ms step gap), consistent with the bus throughput ceiling documented since v45.

Hardware run log: [`hardware_run_log/v49/README.md`](hardware_run_log/v49/README.md)

### v50: Hardware Mitigation Test (Run 36 Policy)
Run `v50` tested physical mitigations for the v49 calf stalls: `HW_CALF_SCALE = 0.85`, `THIGH_DELTA_SCALE = 0.20`, and heavier EMA smoothing on the rear calves.
* **Key Outcome:** ⚠️ **Recovery gate fired 8 times (148 steps, 13.0% of run)** — same bus-chatter gyro artifact as v49. No real falls over 47.4 seconds.
* **Action Saturation:** Increased slightly to 65.9% of steps. The policy lazily pegs the hip and thigh actions at the extreme boundaries (`-1.0` or `+1.0`).
* **Visual Issue 1 (FL "Opening"):** `lf delta_thigh` saturated at `-1.0` (max retraction) 58.4% of the time, fighting the forward CPG swing and visually overextending the leg. 
* **Visual Issue 2 (BR "Bending" / Stall):** `rb delta_thigh` saturated at `-1.0` 91% of the time. The calf servo (BR_cal) experienced 20 stall events. At peak stance, it failed to track the 25.7° command jump at the 25 Hz bus rate, causing a tracking error of >140 PWM and making the leg appear to bend deeply.
* **Next Steps:** Hardware limits reduced further for `v51` (`THIGH_DELTA_SCALE=0.15`, `HW_CALF_SCALE=0.70`). Training environment simulation bounds patched to match, and an L2 action penalty proposed for the next retraining run to prevent saturation.

Hardware run log: [`hardware_run_log/v50/README.md`](hardware_run_log/v50/README.md)

### v51: Control Loop Stability & Four-bar Linkage Backlash
Run `v51` continued testing on the Run 37 / model 4000 policy. The velocity command was ramped from 0.005 to 0.2 m/s.
* **Key Outcome:** ⚠️ **Recovery gate fired 3 times** triggered by STM32 bus-chatter (IMU spikes up to 140 rad/s), not physical falls. Run lasted 33.5 s (791 steps) at 23.6 Hz.
* **Tracking Error:** The average absolute PWM tracking error was 22 counts (~5.3°). Max tracking error hit 119 counts. This is consistent with the `DATA/02_fourbar_linkage/` measured physical backlash limits on the real linkage.

Hardware run log: [`hardware_run_log/v51/README.md`](hardware_run_log/v51/README.md)

### v52: Spinning Exploits & Rear Knee Ground Contact
Run `v52` deployed modified scales to fix the previous saturation issues: `HIP_DELTA_SCALE` lowered to `0.20`, `THIGH_DELTA_SCALE` to `0.12`. `HW_CALF_SCALE` was raised to `0.78`.
* **Issue 1: Still Circles (Unresolved):** Even with clamped scale, the rear left/right hips saturated at −1.0 in >80% of steps. The policy effectively steered continuously to one side.
* **Issue 2: Rear-Right Knee Drag:** `rb_calf cmd_hw` maxed out at +0.634 rad during swing phase, causing the back-right knee to strike the ground. Root cause isolated to a positive `CALF_SIGN['rb']` interacting with an oversized 1.65× boost to the rear trot calf amplitude.

Hardware run log: [`DATA/03_hardware_runs/v52_model4000_run4/README.md`](DATA/03_hardware_runs/v52_model4000_run4/README.md)

### v53: Software Fixes for Circling and Knee Drag (Requires Retraining)
Run `v53` applied two runtime software fixes on top of the model_4000 run:
* **Hip Action Cap:** Applied a hard ±0.65 limit to rear hips before scaling to prevent ±1.0 saturation locking. The saturation hit 0%, but the policy *mean* remained deeply biased (-0.737). Result: robot still circled right at ~179°/s (completing a circle in ~2s).
* **Knee Drag Fix:** Reduced the rear trot calf boost from `1.65` to `1.30`. Knee pressing decreased from 39% of steps to 9.8%. Visually acceptable.
* **Conclusion & Isaac Lab Fix:** The circular spinning exploit cannot be solved in deployment code alone. The Isaac Lab training environment (`rospug_env.py`) has been updated with two new rewards (`W_YAW_RATE = -3.0` and `W_HIP_ASYM = -0.5`) to strictly penalize continuous non-commanded yaw rate (which wasn't being penalized enough by heading drift alone) and left-vs-right hip asymmetry. Retraining is now required.

Hardware run log: [`DATA/03_hardware_runs/v53_model4000_run5/README.md`](DATA/03_hardware_runs/v53_model4000_run5/README.md)

> ⚠️ **obs_stats.npz note:** The `obs_stats.npz` for the model_4000 checkpoint was manually extracted from the `.pt` checkpoint after the run, as `play.py` does not automatically export it. See the [Observation Normaliser](#observation-normaliser-obs_statsnpz) section above for the regeneration procedure. Dims 1 and 2 (`vy`, `yaw_rate`) have zero variance — safe for straight-line walking but OOD if non-zero lateral/heading commands are used.

### v54: STM32 Serial Bus Chatter Confirmed as Root Cause of Degradation
Run `v54` deployed the model_4000 policy (with v53 hip cap and knee fixes). Duration: 68s, 9 recovery events.
* **Root cause isolated — bus chatter:** Deep JSONL analysis confirmed gyro spikes to ±128 rad/s are caused by **IMU crosstalk on the shared STM32 serial bus** as servo current draw ramps up. The gyro data in the policy observation was being clamped by `GYRO_CLIP=5.0`, but the raw spikes still reached the recovery gate's `gyro_mag` check and the VE history.
* **Recovery pattern:** Every recovery triggered exactly when `gyro_mag` crossed the 80 rad/s threshold — not from a real fall. The chassis was stable throughout (|pitch|<2°, |roll|<2°).
* **Fix queued:** Add a 3-sample per-axis **median filter** (`_ingest_gyro()`) in `pug_rl_node.py` to kill single-step impulse spikes at the ingestion point, before either the policy obs or recovery gate sees the value.

Hardware run log: [`hardware_run_log/v54/README.md`](hardware_run_log/v54/README.md)

### v55: Gyro Median Filter Applied — New Root Cause Found (Servo Desync)
Run `v55` added the `_ingest_gyro()` 3-sample per-axis median filter and raised the recovery gyro threshold from 80→200 rad/s. Duration: 50s, 7 recovery events.
* **Gyro filter working:** `gyro_mag > 200` = 0 occurrences. The filter cleanly eliminated the previous trigger path.
* **New root cause — servo desync gate:** Pre-recovery window analysis showed `gyro_mag = 1.0` at every recovery trigger. The culprit is the `_PWM_DESYNC_THRESH` check: the policy enters an **oscillatory saturated hip pattern** (`lf=+1, rf=+1, lb=−0.79, rb=−0.79`) which drives large rapid CPG swing commands that physical servos cannot track at 24 Hz, pushing `pwm_delta` above the 120-count threshold for 2+ steps.
* **Fixes applied:**
  1. Raised `_PWM_DESYNC_THRESH` from 120→150 counts and required 3 consecutive violations (was 2).
  2. Extended the `±0.65` hip action cap from rear hips only → **all 4 hips**.
  3. Added a per-step **hip action rate-limiter** (`MAX_HIP_DELTA=0.25/step`) to prevent step-to-step CPG jumps.
* **Conclusion:** Deployment-side mitigations are insufficient. The policy must be retrained with stronger hip regularization.

Hardware run log: [`hardware_run_log/v55/README.md`](hardware_run_log/v55/README.md)

### v56: Hip Cap + Rate-Limiter — Still Degrading (Requires Retraining)
Run `v56` deployed the v55 fixes. Duration: 43s, 6 recovery events (similar rate).
* **Caps are applied but degradation persists:** The hip cap and rate-limiter reduce peak tracking errors but cannot fully suppress the oscillatory pattern because the policy has learned it as a stable attractor. `pwm_delta > 100` still occurs in 6.9% of steps (max=140).
* **Isaac Lab fix (Run 43):** Two new reward terms added to `rospug_env.py`:
  - `rew_scale_action_l2_hip = -0.25` — penalizes hip action *magnitude* 5× harder than thigh dims
  - `rew_scale_action_rate_hip = -0.50` — penalizes step-to-step hip action *rate-of-change* directly
  - These are logged to TensorBoard as `rew/action_l2_hip` and `rew/action_rate_hip` for monitoring.
* **Retraining required.** Next hardware run will use the retrained policy.

Hardware run log: [`hardware_run_log/v56/README.md`](hardware_run_log/v56/README.md)

### v57: New Model (Run 43) — Circles Due to RF Calf Tracking Asymmetry

Run `v57` deployed the Run 43 policy (trained with `rew_scale_action_l2_hip=-0.25` + `rew_scale_action_rate_hip=-0.50`). Duration: 34.6s, **7 recovery events**. Robot travelled in a clockwise circle instead of straight forward.

#### What Happened

Initial hypothesis (from action-space analysis) pointed to LF hip saturation (`mean=+0.884`, 71% of steps at `|a|≥0.9`) creating a left-right hip mean imbalance of `+0.197`. However, cross-checking against the **actual PWM commands** refuted this:

> Both v56 and v57 have near-zero lateral hip PWM asymmetry (v57: L−R = **+0.10 counts from neutral**). The action-space imbalance is cancelled out by the CPG over a gait cycle.

The real cause is **mechanical swing amplitude asymmetry** between RF and LF calves:

| Servo | Joint | Mean Tracking Error | Cumulative Span |
|---|---|---|---|
| S9 (RF calf) | rf_calf | **37.6 counts** | 126 counts |
| S3 (LF calf) | lf_calf | 19.1 counts | **86 counts** |

RF calf swings 47% more than LF calf — despite receiving similar commands — because its servo physically lags and overruns. The right side pushes harder against the ground, generating a net CW yaw torque.

CPG phase symmetry was confirmed perfect in both runs (`LF+RB hip θ ≈ 0`, `LB+RF hip θ ≈ 0`), ruling out oscillator bias.

#### Reward Changes (Isaac Lab — addresses LF hip saturation for next run)

1. `rew_scale_hip_asym`: **`-1.0 → -3.0`** — at `W=-1.0` the observed L-R imbalance of 0.197 cost only −0.197/step, insufficient to deter LF hip locking. At `W=-3.0`: −0.59/step (~12% velocity budget).
2. `rew_scale_hip_indiv = -0.15` **(new)** — per-leg individual hip L2 that fires on each dim independently: `LF=+0.884` now costs `−0.117/step` on top of shared L2. Combined hip L2 at saturation rises from `−0.25 → −0.40/dim` (60% stronger).

#### Deployment Fixes (`pug_rl_node.py` — addresses RF calf tracking)

1. **`HW_CALF_SCALE_RF = 0.65`** (new) — RF-specific calf amplitude, reduced from effective 0.78. Target: RF calf span 126 → ~105 counts ≈ LF's 86 counts.
2. **RF calf EMA alpha `0.38 → 0.30`** — heavier smoothing on S9; response τ rises from 54 ms → 78 ms at 30 Hz.
3. **Predictive PWM lead (`K_LEAD_RF_CALF = 0.25`)** — nudges S9 command forward by 25% of the current step delta before EMA; at 37-count lag → +9 count pre-correction.
4. **`K_ROLL = 0.8 → 0.4`** — halves the roll feedforward on all hips; with 50%+ gyro spike rate corrupting roll estimates, the feedforward was contributing a small but asymmetric bias.

* **Conclusion:** The oscillatory hip saturation penalty (Run 43) succeeded in reducing hip step-reversals (318 → 85 steps with `hip-delta > 1.5`) but the policy compensated by increasing thigh saturation (24% → 46% of steps with `|thigh| ≥ 0.9`). The mechanical asymmetry of RF calf is the proximate cause of circling and must be corrected at deployment; the reward changes target the policy's compensation behaviour.

Hardware run log: [`hardware_run_log/v57/README.md`](hardware_run_log/v57/README.md)

### v58 & v59: Persistent Asymmetry and Circling
- **Observation:** In `v58`, the robot moved well initially but then movement degraded and the robot circled. In `v59`, the back right leg and front left leg lost synchronization, and the robot continued to circle.
- **Root Cause:** Log analysis confirmed that the base CPG output remained perfectly symmetric (LF/RB oscillators identical), meaning the RL policy was the active agent driving the asymmetry. The policy struggled to maintain stable movement using the 8-dim residual control scheme (where it output deltas added to hardcoded `AMP` constants). The hardcoded calf multipliers and clipping logic further complicated the sim-to-real gap.
- **Conclusion:** The residual action space was insufficient for stable locomotion. A structural change to the action space was required.

Hardware run logs: [`hardware_run_log/v58/README.md`](hardware_run_log/v58/README.md)

### v60: PMTG Architecture — First Successful Run ✅

Run `v60` deployed the first 16-dim PMTG policy (~2000 training iterations). Duration: **35.7s** (1,071 steps @ 30 Hz), 5 recovery events.

#### Architectural Changes (vs v57–v59)

| | v57–v59 (Residual, 8-dim) | v60 (PMTG, 16-dim) |
|---|---|---|
| **Action space** | `delta_thigh[4]`, `delta_hip[4]` residual offsets | `thigh_amp[4]`, `hip_signed[4]`, `calf_amp[4]` absolute |
| **Calf control** | Hardcoded `CALF_AMP × 2.0625×` rear multiplier | Policy-learned per-leg `calf_amp[4]` |
| **Bounds** | Hard clipping + rate-limiters | Sigmoid/tanh → natural soft clamping |
| **Obs space** | 52-dim | 60-dim (16-dim prev action history) |
| **Circling** | Yes | Not observed ✅ |

#### Key Results

| Metric | Value |
|---|---|
| Duration | 35.7s — **longest stable run to date** |
| Thigh diagonal asymmetry \|LF−RB\| | **0.0034 rad** (near-zero) |
| Thigh diagonal asymmetry \|LB−RF\| | **0.0051 rad** (near-zero) |
| Mean saturation fraction | 31.5% (no saturation explosion) |
| Hip |LF−RB| asymmetry | 0.054 rad (expected; reduces with training) |
| Recovery events | 5 starts (one per ~7s) |

Thigh amplitudes settled in `[0.14, 0.26]` rad — well within the `[0.06, 0.35]` bound. Hip amplitudes stayed small (`|mean| < 0.08` rad), confirming the policy is not relying on hip to locomote. No circling observed — the diagonal symmetry reward and absolute amplitude architecture together enforce symmetric trots.

#### Outstanding Issues
- Hip asymmetry (`|LF−RB| = 0.054 rad`) will reduce with more training iterations.
- Left-side servos (S3/S6/S9) have higher PWM spans (~115 counts) vs right side (~90 counts). Worth monitoring.
- 5 recovery events at 2000 iterations; expected to reduce significantly by 5000+ iterations.

Hardware run log: [`hardware_run_log/v60/README.md`](hardware_run_log/v60/README.md)


## Key References

| Resource | Purpose |
|---|---|
| Visual CPG-RL (in `papers/`) | PMTG architecture, LSTM latency findings, reward shaping |
| **SYNLOCO** (in `papers/`) | CPG + RL hybrid locomotion framework; basis for SYNLOCO-VE |
| **SYNLOCO-VE** (in `papers/`) | Neural velocity estimator architecture (3-layer MLP, ELU, Section 4.2) |
| Su et al. 2024 — *Drones 8, 323* | Coupled Hopf oscillator concept adapted for 12-oscillator quadruped leg-phase network |
| **Gait characterisation and classification in horses** (`papers/`) | Biomechanical ground truth: duty factor decays dynamically with speed |
| Sprowitz et al. — *Oncilla Robot* (Frontiers 2018) | AA-amp and ASL turning strategies |
| Bellegarda & Ijspeert 2022 — *IEEE RA-L* | PMTG: RL modulating CPG oscillator setpoints directly |