# ROSpug RL — Technical Reference

> **Legacy documentation:** This README describes the archived MuJoCo/SB3 stack and older 30–50 Hz assumptions. It is not the active RSL-RL/Isaac Lab training or ROS hardware-deployment specification. For the current 20 Hz, 1.90 s-trot, 16-action PMTG baseline, see the repository root `README.md` and `/home/chaitanya/rospug/README.md`.
>
> Detailed documentation for the MuJoCo simulation, CPG controller, IMU stabilisation, multi-gait blending, and RL pipeline design.
>
> **Archived status:** Phase summaries and hardware run history below describe former MuJoCo/SB3 and LSTM workflows. Their deployment rates, observation-normalization instructions, and run status do not describe the active Isaac Lab/RSL-RL ONNX path.
>
> **Current-code pointer (2026-10-13):** The active Isaac Lab CPG uses per-servo modeled calf command bounds, a small calf-excursion regularizer, and foot-tip slip shaping based on estimated near-ground contact. The clearance reward is not explicitly gated by commanded CPG swing, and the contact estimate is not a contact-sensor measurement. This README remains a historical MuJoCo/SB3 reference; consult the repository root README and `/home/chaitanya/rospug/README.md` for current training/deployment instructions. A fresh Isaac Lab run and staged validation are required before deployment.

---

## Hardware

| Component | Spec |
|---|---|
| Robot | Hiwonder ROSpug (12-DOF quadruped) |
| Robot onboard | Jetson Nano, Ubuntu 18.04, ROS Melodic |
| Dev machine | Acer Predator PT315-52, GTX 1650 Ti (4 GB VRAM) |
| Servos | Hiwonder **HTS-30HS** — 30 kg·cm / **2.94 N·m stall @ 12V**, 10.47 rad/s no-load speed, 0–240° / 1000-unit resolution |

---

## Hardware Characterisation — Empirical Ground Truth

> Full dataset: `../src/pug_bringup/scripts/hw_characterisation.json`  
> Full annotated reference: `HW_CHARACTERISATION_README.md`  
> ⚠️ **All measurements are unloaded (robot suspended in air).** Loaded re-runs are the highest-priority remaining work.

### Communications & Timing

| Metric | Measured Value | `pug_env.py` constant to set |
|--------|---------------|------------------------------|
| Mean RTT | 21.0 ms | `DR_LATENCY_RANGE` centre |
| RTT p5–p95 | **17–31 ms** | ✅ Calibrated in current code |
| Effective servo poll rate | **46.9 Hz** | `EFFECTIVE_POLL_HZ` |
| 12-servo command at 100 Hz | ✅ Achievable | `COMMAND_HZ = 100` |
| **Actual Jetson inference rate** | **~49–51 Hz** | LSTM ~14 ms → effective Hz is ~50, not 100 |
| Worst-case spike | 111.4 ms | Include in latency buffer |
| Encoder quantisation | **0.004189 rad/count** | `ENCODER_QUANT_RAD` |
| Velocity observation noise | **0.197 rad/s** (1 count / poll dt) | `VELOCITY_OBS_NOISE_RAD_S` |

### Actuator Dynamics — Frequency Response (Bode, Unloaded, Small Signal)

| Joint | Servo | -3 dB Bandwidth | CPG trackable limit |
|-------|-------|----------------|---------------------|
| Hip | 6 | **5.5 Hz** | <1.5 Hz for <40° lag |
| Thigh | 5 | **5.5 Hz** | <1.5 Hz for <40° lag |
| Calf | 4 | **5.5 Hz** | <1.5 Hz for <40° lag |

> The 2 Hz Trot CPG used in Phase 5 v2 sits just above the 1.5 Hz tracking limit. The thigh accumulates ~58° phase lag at 2 Hz — the policy must compensate for this implicitly via the residual action.

### Actuator Dynamics — Step Response (Unloaded, Large Signal)

| Joint | Rise Time | Overshoot | Settling (2%) | Note |
|-------|-----------|-----------|---------------|------|
| Hip | 120.3 ms | 1.0% | 237.3 ms | Slowest joint — likely inertia |
| Thigh | 78.4 ms | 2.0% | 231.9 ms | Fastest |
| Calf | 100.7 ms | 0.0% | 221.6 ms | Zero ringing |

> Rise times are slew-rate limited (large 48° step). Rerun at 25/50/100 unit steps to separate slew limit from small-signal BW.

### Backlash

| Joint | Backlash (units) | Backlash (rad) | Note |
|-------|-----------------|----------------|------|
| Hip | 0.05 | 0.00021 rad | Below 1 encoder count — effectively zero |
| Thigh | 0.05 | 0.00021 rad | Below 1 encoder count — effectively zero |
| Calf | **0.40** | **0.00168 rad** | Real — four-bar linkage play |
| Linkage only | — | **0.00147 rad** | Calf mechanical play beyond servo gearbox |

### Servo Specification vs. Simulation Limits

| Parameter | Datasheet | SI | `pug_scene.xml` match |
|-----------|-----------|----|-----------------------|
| Stall torque | 30 kg·cm @ 12V | **2.94 N·m** | `actuatorfrcrange="-2.9 2.9"` ✅ |
| No-load speed | 0.10 s/60° | **10.47 rad/s** | Consistent with 78 ms rise times in Test 7 |
| Resolution | 0–240° / 1000 units | **0.004188 rad/unit** | Test 11 measured 0.004189 ✅ |

> ⚠️ 2.9 N·m is the **stall** torque at a perfect 12V. Real continuous torque during walking is 50–70% of that, and battery sag (~167 mV under load) reduces it further. Apply a `r_torque` penalty in the reward function to prevent the policy from relying on unreachable stall torques.

### IMU Static Characterisation

| Axis | Gyro bias (rad/s) | Gyro noise σ | Accel bias (m/s²) | Accel noise σ |
|------|-------------------|--------------|-------------------|---------------|
| X (forward) | +0.01169 | 0.00229 | +0.046 | **0.238** |
| Y (lateral) | -0.00525 | **0.01423** | **+0.589** | 0.033 |
| Z (vertical) | -0.00133 | 0.00261 | +0.052 (≈ g) | 0.162 |

> ⚠️ Y-axis gyro noise is **6× higher** than X/Z — investigate (mechanical vibration vs. sensor). Y-axis accel bias of **+0.589 m/s²** is anomalously large and consistent across runs.  
> ⚠️ ROS driver covariance is **141× too small** for the X-axis (0.0004 hardcoded vs. 0.0566 measured).  
> ⚠️ `/ros_robot_controller/imu_raw` publishes **empty quaternions (all zeros)**. `pug_rl_node.py` now reconstructs a valid quaternion from `atan2(accel)` as a fallback. The `imu_filter` complementary filter in `driver.launch` is the preferred solution when available.

## Current Status ✅

### Infrastructure

- [x] **Training container**: `rospug-train:latest`
  - Base: `nvidia/cuda:12.6.3-cudnn-devel-ubuntu24.04`
  - Python 3.12 (system), PyTorch cu126, MuJoCo, Stable-Baselines3, TensorBoard
  - Headless rendering via OSMesa (`MUJOCO_GL=osmesa`)
  - Build: `docker compose build rospug_train`
  - **Fix for `mmap` build errors**: use `apt-get update -o APT::Sandbox::User=root` (already in Dockerfile.train)

- [x] **Deployment container**: `rospug-deploy:latest`
  - Base: `osrf/ros:melodic-desktop-full` (Ubuntu 18.04)
  - ROS Melodic, Gazebo, Python 3.8 venv at `/opt/rl_venv/`
  - Build: `docker compose build rospug_deploy`

- [x] **Native hardware deployment** (Jetson Nano, no Docker required)
  - Python 3.8 venv at `~/rl_venv/` on the Jetson
  - `pug_rl_node.py` supports `_sim:=false` (hardware) and `_sim:=true` (Gazebo) modes
  - Telemetry logged as JSONL to `~/pug_rl_logs/`
  - 3 successful runs completed — symmetric leg motion confirmed

### MuJoCo Model (`pug_scene.xml`)
- [x] URDF exported from xacro and stripped of ROS-only elements (`scripts/xacro_to_urdf.py`)
- [x] **Isaac Sim Export:** Standalone `isaac_sim_assets/pug.urdf` automatically injected with ground-truth hardware limits and masses.
- [x] `pug_scene.xml` is the **single source of truth** for all physics parameters
- [x] **Actuators**: `kp=25.0`, position controllers, all 12 joints
- [x] **Torque limits**: `±2.9 N·m` on all joints (matches physical Hiwonder 30 kg·cm servo spec)
- [x] **Joint damping**: `0.8 N·m·s/rad` applied only to hinge joints via `<default>` — floating-base DOFs are correctly undamped
- [x] **Foot friction**: `friction="0.8 0.02 0.01"` on all 4 foot geoms
- [x] **Timestep**: `0.001 s` (1000 Hz)
- [x] **IMU site**: `imu_site` with accelerometer, gyro, and quaternion sensors
- [x] **LiDAR**: 60 rangefinders (12 sectors × 5 sub-rays), min-pooled to 12 sector readings
- [x] **Warehouse obstacles**: perimeter walls + internal baffles (used in Phase 3+ training)
- [/] **Hardware characterisation**: 15/17 tests complete; `hw_characterisation.json` is the ground-truth DR calibration source. Tests 6 and 7 (loaded bandwidth + step response) are **PENDING** and must be re-run with robot bearing weight before these actuator constants are used for physics model tuning.
- [ ] **Loaded actuator re-runs**: Tests 6, 7 need repeating with robot on ground (highest priority before final DR config)

### Joint Layout

```
[0] lf_joint   [1] lf_thigh   [2] lf_calf     ← left front
[3] lb_joint   [4] lb_thigh   [5] lb_calf     ← left back
[6] rf_joint   [7] rf_thigh   [8] rf_calf     ← right front
[9] rb_joint  [10] rb_thigh  [11] rb_calf     ← right back
```

Forward direction is **+X**. Oscillator indices match joint indices.

---

## Quick Start (Training Container)

```bash
# Build and enter the training container
docker compose build rospug_train
docker compose run --rm -w /root/pug_ws rospug_train bash

# Inside the container
cd ~/pug_ws

# ── CPG Gait Visualiser ────────────────────────────────────────
python3 pug_rl/visualize_gaits.py --gait trot
python3 pug_rl/visualize_gaits.py --gait trot --turn-strategy aa   --turn-rate  1.0
python3 pug_rl/visualize_gaits.py --gait trot --turn-strategy asl  --turn-rate -1.0
python3 pug_rl/visualize_gaits.py --gait trot --turn-strategy tank --turn-rate  1.0
python3 pug_rl/visualize_gaits.py --gait trot --reverse

# Override IMU gains
python3 pug_rl/visualize_gaits.py --gait trot --k-pitch 1.5 --k-roll -0.4

# ── PPO Training ──────────────────────────────────────────────
# ── MLP Policy (PPO + MlpPolicy) ────────────────────────────────
# Fresh run from scratch
python3 pug_rl/train_ppo.py --run-name my_run --timesteps 1000000

# Resume MLP from a checkpoint
python3 pug_rl/train_ppo.py \
    --resume pug_rl/runs/mixed_phase8_gentle_highspeed/best_model \
    --timesteps 1000000 \
    --run-name mixed_phase9 \
    --lr 1e-5

# ── LSTM Policy (RecurrentPPO + MlpLstmPolicy) ──────────────────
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

# ── Evaluate ─────────────────────────────────────────────────────
# MLP evaluation
python3 pug_rl/eval_policy.py \
    --run pug_rl/runs/mixed_phase8_gentle_highspeed \
    --episodes 3 --vx 0.3 --vy 0.0 --yaw 0.0

# LSTM evaluation (--recurrent flag is mandatory)
python3 pug_rl/eval_policy.py \
    --run pug_rl/runs/lstm_phase1_foundation \
    --episodes 3 --vx 0.3 --vy 0.0 --yaw 0.0 --recurrent

# Live 3D viewer (requires X11: run xhost +local:docker on host first)
python3 pug_rl/eval_policy.py \
    --run pug_rl/runs/mixed_phase8_gentle_highspeed \
    --episodes 1 --vx 0.3 --vy 0.0 --yaw 0.0 --live

# Save MP4 video (requires imageio[ffmpeg] installed in image)
python3 pug_rl/eval_policy.py \
    --run pug_rl/runs/mixed_phase8_gentle_highspeed \
    --episodes 1 --vx 0.3 --vy 0.0 --yaw 0.0 --video

# ── TensorBoard ─────────────────────────────────────────────────
tensorboard --logdir pug_rl/runs --host 0.0.0.0 --port 6006
```

### Hardware Deployment (Jetson Nano — native, no Docker)

```bash
# Stop the conflicting background service (locks serial port)
sudo systemctl stop pug_bringup.service
sudo systemctl disable pug_bringup.service

# Kill stale ROS processes
sudo killall -9 rosmaster roslaunch python python3

# Start ROS + drivers
roscore &
roslaunch pug_bringup driver.launch

# In a new terminal — run the LSTM policy (hardware mode, 50 Hz)
cd ~/pug/src/pug_bringup/scripts
~/rl_venv/bin/python pug_rl_node.py \
    _model_path:=best_model.zip \
    _recurrent:=true \
    _ctrl_hz:=50

# Gazebo simulation mode (toggle with _sim:=true)
~/rl_venv/bin/python pug_rl_node.py _model_path:=best_model.zip _recurrent:=true _sim:=true

# View telemetry logs
ls ~/pug_rl_logs/*.jsonl
```

### Isaac Sim Export (URDF Generation)

For physics-accurate transfer to NVIDIA Isaac Sim, generate the standalone URDF from the root workspace directory. This script automatically injects the correct ground-truth masses (1.65 kg), joint dynamics (0.8 damping), and actuator limits (2.94 Nm, 10.47 rad/s) derived from the characterisation data.

```bash
# Generate the Isaac Sim assets (no ROS installation required)
python3 scripts/xacro_to_urdf.py --output isaac_sim_assets/pug.urdf --strip-gazebo

# Copy the meshes into the asset folder
mkdir -p isaac_sim_assets/meshes
cp -r src/pug_description/meshes/* isaac_sim_assets/meshes/
```
> **Isaac Sim Note:** Ensure `Fix Base Link` is False on import, and manually apply the `5.5 Hz` actuator low-pass filter (τ = 0.029 s) in the USD properties.

> **Important:** `eval_policy.py` expects `--run <run_directory>` (the folder path, not the `.zip` file).
> It automatically loads `best_model.zip` and `vecnormalize.pkl` from that directory.
> Do **not** pass `best_model.zip` directly — you will get a `FileNotFoundError`.
> When evaluating an LSTM checkpoint, always add `--recurrent`. Omitting it silently runs MLP-style inference on an LSTM model, producing garbage actions.

**Command velocity limits** (Phase 8 / LSTM Phase 1 — hardware-capped):

| Parameter | Min | Max | Note |
|---|---|---|---|
| `--vx` (forward) | −0.1 m/s | **+0.40 m/s** | Empirical 5.5 Hz servo BW limit |
| `--vy` (lateral) | −0.1 m/s | +0.1 m/s | |
| `--yaw` (turn rate) | −0.4 rad/s | +0.4 rad/s | |

---

## CPG Controller (`visualize_gaits.py`)

### Architecture

![Coupled Hopf CPG Equation](12-Oscillator_Coupled_Hopf_CPG_Network.png)

Coupled Hopf oscillator concept adapted from Su et al. 2024 (*Drones 8, 323*).

Each oscillator `i` follows:

```
ẋᵢ = αᵢ(Aᵢ² − rᵢ²)xᵢ − ωᵢyᵢ + Σⱼ kᵢⱼ[cos(φᵢⱼ)xⱼ − sin(φᵢⱼ)yⱼ]
ẏᵢ = αᵢ(Aᵢ² − rᵢ²)yᵢ + ωᵢxᵢ + Σⱼ kᵢⱼ[sin(φᵢⱼ)xⱼ + cos(φᵢⱼ)yⱼ]
```

All oscillators run as **unit oscillators** (`A=1`). Physical amplitude is applied downstream during the joint command mapping.

### Key Design Decisions

| Decision | Rationale |
|---|---|
| Unit oscillator (`A=1`) | Decouples phase synchronisation from physical amplitude |
| Binary adjacency matrix `adj` | Prevents dense coupling of unconnected joints |
| Hip oscillators **decoupled by default** | Prevents hip nodes from perturbing the thigh limit cycle |
| Calf lags thigh by `π/2` | Ensures the foot clears the ground before the thigh swings forward |
| `set_gait()` does NOT re-seed oscillator state | Allows smooth gait transitions without phase discontinuity |

### Gaits & Duty Factors

**Phase naming collision fix**: the old overloaded variable `beta` (used as a discrete gait ID) has been renamed to `gait_id` throughout the codebase. The true biomechanical symbol β (duty factor) is now dynamically computed based on forward speed, replacing the static Hildebrand model (Robilliard 2007).

| Gait | `gait_id` | Period | Freq | Duty Factor (β) | Source |
|---|---|---|---|---|---|
| Trot | 1 | **0.50 s** | **2.0 Hz** | 0.50 | Hildebrand 1965 |
| Amble | 2 | 0.70 s | 1.43 Hz | 0.60 | Hildebrand 1965 |
| Walk | 3 | 0.72 s | 1.39 Hz | 0.75 | Hildebrand 1965 |

> **Phase 5 change:** Trot period was reduced from **1.00 s → 0.50 s** (doubles stride frequency from 1 Hz to 2 Hz) to increase the maximum achievable forward velocity ceiling. This is the primary change motivating Phase 5 retraining.

The `calf_offset` is calculated dynamically per gait using the formula:
```
offset = A × sin(π × (duty_factor − 0.5))
```

---

## Multi-Gait Blending (Option B) — Current Architecture

The key architectural advancement over prior single-gait training: the robot runs **two parallel CPG controllers simultaneously** (one Trot, one Walk), both driven by a **shared master phase clock**. The RL policy outputs a mixing weight α ∈ [0, 1] at every step.

```
α = 1.0  →  Pure Trot (fast, diagonal pairs)
α = 0.0  →  Pure Walk (stable, sequential)
```

### 9-Dim Action Space

```
Action ∈ ℝ⁹:
  [Δthigh_lf, Δthigh_lb, Δthigh_rf, Δthigh_rb]  ← per-leg stride amplitude deltas
  [Δhip_lf,   Δhip_lb,   Δhip_rf,   Δhip_rb  ]  ← per-leg lateral splay deltas
  [α]                                             ← learned gait mixing weight
```

### Shared Phase Clock

The master frequency `ω_blend` is computed at every step:
```
ω_blend = α × ω_trot + (1 - α) × ω_walk
```
Both CPGs advance by the same `ω_blend`, eliminating phase drift between the two parallel Hopf networks. Joint commands are then blended:
```
cmd_joint = α × cmd_trot + (1 - α) × cmd_walk
```

### Observation Space (65-dim)

```
[0:3]   Base RPY (roll, pitch, yaw)
[3:6]   IMU angular velocity (gyro)
[6:9]   IMU linear velocity (vx, vy, vz)
[9:21]  Joint positions (12)
[21:33] Joint velocities (12)
[33:42] Previous action (9)
[42:45] Command velocity (vx, vy, yaw_rate)
[45:57] LiDAR (12 sectors, min-pooled from 5 sub-rays each)
[57:65] CPG thigh phase sin/cos × 4 legs
```

---

## IMU Closed-Loop Stabilisation

Roll and pitch angles are extracted from `imu_quat` every physics step and used to modulate CPG output.

### Pitch Stabilisation (`k_pitch = 1.5`)

Modulates the **calf stance offset** differentially between front and rear legs:

```
if nose-down (pitch > 0):
    front legs offset += k_pitch × pitch   ← extend front (raise chest)
    rear  legs offset -= k_pitch × pitch   ← retract rear (drop hips)
```

### Roll Stabilisation (`k_roll = −0.4`)

Injects a **DC hip-joint offset** (`hip_base`) to widen the base of support on the falling side:

```
ctrl[i_hip] = hs × (curr_hip_amp × θ[i_hip]) + hip_base
```

`hip_base = ±k_roll × roll` — left legs get `−k_roll × roll`, right legs get `+k_roll × roll`.

> **Important:** `hip_base` is a DC bias, not a zero-mean oscillation. `Δhip_amp` from the RL action space cannot substitute for `k_roll`. Both gains are kept active during RL training.

---

## Neural Velocity Estimator (SYNLOCO-VE)

For real-world deployment where IMU-integrated velocity drifts rapidly, we implemented the neural velocity estimator from the SYNLOCO-VE paper (Section 4.2).

- **Architecture:** 3-layer MLP (`512 → 256 → 128` neurons) with ELU activations.
- **Input:** 2,100-dim vector (50-step sliding history of 42 proprioceptive features).
- **Output:** 3-dim trunk linear velocity `(vx, vy, vz)`.
- **Proprioceptive Features:**
  - Angular velocity from gyro (3)
  - Gravity vector from IMU quaternion (3)
  - Joint positions (12) and velocities (12)
  - Command velocity (3)
  - Previous RL action (9)
- **Dataset:** 500,000 steps (34 mins of simulation) collected via `collect_ve_data.py`.
- **Accuracy:** The trained model (`runs/ve_estimator/ve_best.pt`) achieved a Mean Absolute Error of **~1.2 cm/s**, comfortably clearing the 5 cm/s threshold required for stable hardware deployment.

---

## Turning Strategies

All three strategies are **additive modifiers** applied on top of the running CPG output — the base gait is not modified when `--turn-strategy none` (default). A 2-second linear ramp prevents abrupt foot-slip at turn onset.

| Strategy | Turn rate (10s) | Radius | Best for |
|---|---|---|---|
| `aa` (Adductor Amplification) | −56° | Medium arc | Smooth turns, speed preserved |
| `asl` (Asymmetric Stride Length) | +81.5° | Small | Sharp turns, uneven terrain |
| `tank` (Skid-Steer Spin) | +105.8° | ~0 (in-place) | Tight spaces, warehouse maze |

### `aa` — Adductor/Abductor Amplification

Activates the **hip oscillators** and drives them in-phase with the thigh oscillators, but applies a front-vs-back sign flip:

```
a_hip[front] = +λ × turn_rate × AA_MAX × ramp(t)
a_hip[rear]  = −λ × turn_rate × AA_MAX × ramp(t)
```

The front legs splay outward (abduct) while the rear legs splay inward (adduct), creating a continuous lateral pivot. Because the foot paths are only widened/narrowed — not reversed — forward speed is largely preserved. `AA_MAX = 0.15 rad` is the empirically verified stability upper bound.

### `asl` — Asymmetric Stride Length

Shortens the thigh swing amplitude of the **inside** legs while keeping the outside legs at full amplitude — equivalent to a differential-drive wheel speed ratio:

```
A_thigh[inside] *= (1.0 − min(0.7, |turn_rate|) × ramp(t))
```

The inside legs take shorter steps per cycle, so the body curves toward the inside. Turning radius is much tighter than AA because the stride-length difference scales with `turn_rate` up to a 70% reduction. The trade-off is a moderate forward-speed loss as the inside legs contribute less net propulsion.

### `tank` — Skid-Steer Spin

The inside legs are **phase-inverted** (effectively walk backward) while the outside legs continue forward. A simultaneous AA hip-splay prevents the feet from binding laterally against the ground during the opposing motion:

```
A_thigh[inside] *= (1.0 − 2.0 × |turn_rate| × ramp(t))   # → negative = backward
A_hip           = AA-amp applied to both sides for lateral clearance
```

At `turn_rate = 1.0` the inside amplitude flips fully negative, producing true in-place rotation with near-zero X displacement (−0.013 m measured over 10s). This is the most agile strategy and the one best suited for navigating tight corridor junctions.

---

## Reward Function Design (`pug_env.py`)

### Current Reward Weights (Phase 4–5)

| Term | Weight | Formula | Rationale |
|---|---|---|---|
| `r_lin` | +1.0 | `exp(-‖cmd_xy - v_xy‖² / 0.15)` | Velocity tracking; σ=0.15 balances gradient sharpness vs. stability |
| `r_fwd` | +2.5 | `max(0, vxy[0])` | Forward-only bonus; negative vx doesn't cancel the tracking signal |
| `r_ang` | +0.5 | `exp(-(cmd_yaw - gyro_z)² / 0.25)` | Yaw-rate tracking |
| `r_alive` | +0.01 | `1.0` if not terminated | Near-zero; prevents alive-bonus exploitation |
| `r_upright` | +2.0 | `exp(-(roll² + pitch²) / 0.01)` | Sharp Gaussian; collapses beyond ~5° |
| `r_roll` | −3.0 | `\|roll\|` | Linear penalty for sustained lean |
| `r_pitch` | −3.0 | `\|pitch\|` | Linear penalty |
| `r_yaw_drift` | −0.8 | `\|yaw\|` | Heading maintenance (softened from −1.5 to allow speed–heading trade-off) |
| `r_lateral_drift` | −1.5 | `\|vy\|` | Penalises sideways walk (softened from −3.0) |
| `r_torque` | −2×10⁻⁴ | `‖actuator_force‖²` | Energy efficiency |
| `r_action_rate` | −0.05 | `‖Δaction‖²` | Smoothness |
| `r_foot_slip` | −0.05 | contact × horizontal foot velocity | No skidding |
| `r_terminate` | −20.0 | 1 if fell | Terminal penalty |

### Reward Kernel (σ) History

The `σ` in `exp(-‖err‖²/σ)` controls how forgiving the velocity tracking reward is:

| Phase | σ | Effect |
|---|---|---|
| Phase 2 | 0.25 | Permissive — reward stays high (0.59) even at 0.36 m/s error |
| Phase 4 (early, caused collapse) | 0.08 | Too aggressive — reward cliff caused policy divergence at 2.15M steps |
| **Phase 4–5 (current)** | **0.15** | Balanced — sharper gradient without instability |

### VecNormalize — What It Is & When to Reset

`VecNormalize` maintains a running mean/variance of all observation dimensions and reward values and normalises them before feeding the policy. This prevents gradient explosion from large/small-scale inputs.

**Critical Fix in Phase 5:** `train_ppo.py` was updated to automatically load `vecnormalize.pkl` when `--resume` is used. Previously, it was starting with fresh observation normalization stats on every resume, which caused massive performance drops at the start of new phases.

Do **not** use `--no-norm` when resuming a pre-trained policy, as this strips the environment of the normalizer entirely and feeds raw `[-12, 12]` scale LiDAR/joint readings into a network trained on `[-1, 1]`, causing immediate collapse.

---

## Training History (All Runs)

### MLP Policy (PPO + MlpPolicy)

| Run | Cumul. Steps | Best Eval Reward | Avg Speed | CMD_VX_RANGE | σ | Key Changes |
|---|---|---|---|---|---|---|
| `mixed_phase2_run1` | 1M | ~3,702 | ~0.06 m/s | (−0.3, +0.4) | 0.25 | Baseline mixed-gait blending |
| `mixed_phase2_run1_continued` | 2M | ~3,909 | ~0.08 m/s | (−0.3, +0.4) | 0.25 | Resume only |
| `mixed_phase3_fast` | 3M | ~3,895 | ~0.08 m/s | (−0.1, +0.6) | 0.25 | Wider CMD_VX, W_FWD_VEL → 2.5 |
| `mixed_phase4_speed` | 4M | 3,889 ± 321 (step 1.54M) | ~0.10 m/s | (−0.1, +0.6) | 0.08 → 0.15 | σ=0.08 caused collapse; reverted to 0.15 |
| `mixed_phase5_cpg` | ~4.5M | — | — | (−0.1, +0.6) | 0.15 | Aborted — `--no-norm` stripped VecNormalize |
| `mixed_phase5_cpg_v2` | 6M | **4,059 ± 95** (step 2.48M) | **~0.12 m/s** | (−0.1, +0.6) | 0.15 | Trot 2 Hz, correct VecNorm resume, lr=5e-5 |
| `mixed_phase6_hw_sync` | 6.5M | ~2,182 | ~0.22 m/s | (−0.1, +0.6) | 0.15 | DR synced to hw_characterisation.json |
| `mixed_phase7_highspeed` | 7M | ~1,800 | ~0.25 m/s | (−0.1, +0.6) | 0.15 | 30% high-speed curriculum — collapsed at step 450k |
| `mixed_phase8_gentle_highspeed` | 7.5M | ~2,182 | ~0.22 m/s | **(−0.1, +0.40)** | 0.15 | 15% gentle curriculum; CMD_VX capped at 0.40 m/s |

> **MLP best model:** `runs/mixed_phase8_gentle_highspeed/best_model.zip`  
> 100% survival at 0.22 m/s; trips above 0.40 m/s (hardware servo bandwidth limit — not RL failure).

### LSTM Policy (RecurrentPPO + MlpLstmPolicy)

| Run | Steps | Best Eval Reward | Architecture | N_STEPS | BATCH | Key Changes |
|---|---|---|---|---|---|---|
| `lstm_phase1_foundation` | ~500k | ~1,080 | LSTM(512)→FC(256)→FC(128) | 512 | 256 | Fresh training from scratch; **deployed on physical hardware** |
| `lstm_phase2` to `5` | +2.5M | — | same | 512 | 256 | Resumed on Kaggle T4 GPU from phase 1 best_model |
| `lstm_phase6_foundation` | +448k | ~212 | same | 512 | 256 | Resolving asymmetrical limp via penalty fixes; currently in early survival phase (~240 steps eval). |

> **LSTM current best (deployed):** `runs/lstm_phase1_foundation/best_model.zip`  
> Deployed on Jetson Nano. 3 hardware runs completed. Symmetric leg motion confirmed. IMU orientation fix applied — next run will have live roll/pitch feedback.

> **Rollout vs. Eval:** Always use `evaluations.npz` to find the true best checkpoint — rollout reward can dip temporarily during CPG adaptation without affecting the eval-protected `best_model.zip`.

---

## Hardware Run Log

> Logs stored in `../hardware_run_log/`. Format: CSV (early runs) and JSONL (current).

| Run | Steps | Duration | Eff. Hz | Key Observations |
|-----|-------|----------|---------|------------------|
| `pug_rl_20230302_210227.csv` | 749 | 24s | ~31 Hz | First successful run; roll/pitch=0 (IMU bug) |
| `pug_rl_20230302_210447.csv` | 1200 | 34s | ~35 Hz | Vel estimate drifted to +6.9 m/s (gravity not removed) |
| `pug_rl_20260717_192301.csv` | 1839 | 39s | **~49 Hz** | Best run; 0.1% latency spikes; IMU still zeros |
| `pug_rl_20230302_211339.jsonl`| >2000 | 45s | ~50 Hz | **14 crash events.** Asymmetrical limp detected (LF -0.55, RF +0.05). |

**Root causes identified and fixed:**
- All 3 initial runs: `roll=0.0°` `pitch=0.0°` — raw IMU topic sends empty quaternions. **Fixed** in `pug_rl_node.py` via accelerometer-based quaternion reconstruction.
- **IMU Staleness:** The IMU stopped publishing during crashes. **Fixed** via a Recovery Gate in `pug_rl_node.py` that resets to neutral stance if IMU data is stale for >0.5s.
- **Hardware Binding:** Policy attempted huge swings (e.g., 2.0 rad). **Fixed** via hard 100-degree (416.6 PWM) safety clamps in `pug_rl_node.py`.
- **Asymmetrical Limp:** The policy memorized a one-sided gait. **Fixed** in `pug_env.py` by penalizing raw action magnitude (`W_ACTION_MAG = -0.05`) and applying a `±0.015m` Center of Mass perturbation. (Initial attempts at `±0.03m` caused a "suicide" local minimum where the agent chose to instantly fall over rather than accumulate action penalties. This was cured by increasing `W_TERMINATE` to `-100.0`).

- **Fake Joint Data (Sim-to-Real Gap):** The original node echoed raw RL commands as observations because the PWM servos lack hardware encoders. This caused the policy to assume infinitely fast servos. **Fixed** in `pug_rl_node.py` by implementing a First-Order Actuator Dynamics Model (Low-Pass Filter, tau=0.04s) to simulate the physical phase lag and mechanical inertia of the servos.

> **Bug Fix Note:** We also added a custom `SaveVecNormalizeCallback` to `train_lstm.py` so that `vecnormalize.pkl` is saved simultaneously with `best_model.zip`, fixing an issue where resumed runs couldn't properly restore observation statistics if interrupted early.

> **Feature Note:** A linear learning rate decay schedule was added to both `train_ppo.py` and `train_lstm.py`. This schedule decays the learning rate to 0 over the course of the training run, which improves policy convergence and stability in the late stages of training.
---

## Forward Velocity: Bottleneck Resolved ✅

After 4M steps with a 1 Hz Trot CPG, the robot was stuck at **~0.10 m/s average** forward velocity. The residual RL policy can only modulate **amplitude** (how far each leg swings), not **stride rate** (how fast they cycle). At 1 Hz, physical speed was hard-capped at ~0.10–0.15 m/s regardless of reward tuning.

**Fix applied in Phase 5 v2:** Trot period reduced **1.00 s → 0.50 s** (2 Hz), doubling the stride frequency ceiling.

```python
# In GAITS dict in visualize_gaits.py (already applied):
{'gait_id': 1, 'name': 'Trot', 'period': 0.50, ...}
```

**Result:** After retraining with correct VecNorm stats, the policy achieved **1.83m displacement / 0.122 m/s average speed** over 15s (vs ~1.40m / 0.093 m/s before), with minimal lateral drift. The velocity ceiling is now set by the 2 Hz CPG.

---

## Physics Validation

### Actuator Natural Frequency Check

```
Calf link inertia (I_zz) = 1.16×10⁻⁵ kg·m²
kp = 25.0 N·m/rad
ω_n = √(kp / I) = √(25 / 1.16×10⁻⁵) ≈ 1468 rad/s

Timestep = 0.001 s → Nyquist = π / dt = 3141 rad/s
Safety margin: 3141 / 1468 ≈ 2.1×  ✅
```

Domain randomisation can safely sample `kp` up to ~90 N·m/rad before hitting the Nyquist limit.

---

## Reproduce From Scratch

```bash
# 1. Clone
git clone <repo_url> && cd rospug_ws

# 2. Build the training image
docker compose build rospug_train

# 3. Train from scratch
docker compose run --rm -w /root/pug_ws rospug_train \
    python3 pug_rl/train_ppo.py --run-name my_run --timesteps 1000000

# 4. Evaluate
docker compose run --rm -w /root/pug_ws rospug_train \
    python3 pug_rl/eval_policy.py \
        --run pug_rl/runs/my_run \
        --episodes 3 --vx 0.3 --vy 0.0 --yaw 0.0
```

---

## Sim-to-Real Transfer (Deployment)

**Historical status:** This section documents the legacy SB3/LSTM deployment flow.

- Connect to physical robot via WiFi (`HW*`, pw: `hiwonder`)
- Servo conversion is handled by `_action_to_pwm()` in `pug_rl_node.py`: radians → PWM using `RAD_TO_PWM = 1000/4.1888` with per-joint mechanical offsets (±45° on thighs, sign flips on calf/hip)
- Hardware mode is activated with `_sim:=false` (default). Gazebo mode uses `_sim:=true`.
- **Legacy normalization note:** The old SB3/LSTM models required external VecNormalize statistics. The current Isaac Lab ONNX actor embeds `EmpiricalNormalization`; pass raw observations and do not apply `obs_stats.npz` a second time.

### Physical Tuning Offsets

If legs are misaligned relative to simulation, adjust these constants at the top of `pug_rl_node.py`:
```python
HW_THIGH_OFFSET_FRONT = 0.25   # rad — shift front thighs forward
HW_THIGH_OFFSET_BACK  = 0.00   # rad — shift back thighs
HW_CALF_OFFSET_FRONT  = 0.00
HW_CALF_OFFSET_BACK   = 0.00
```

### Pending Sim-to-Real Improvements
1. **[TOP PRIORITY] Torque overload sweep** — Current `W_TORQUE = -2e-4` may still permit stall-torque exploitation near the physical 2.9 N·m limit. A coefficient sweep (e.g., `-1e-3`, `-5e-4`, `-2e-4`) with a short retrain needed to find the lowest value that prevents overloading without inducing limp.
2. **Loaded actuator re-runs** — Tests 6 and 7 with the robot bearing weight. All current actuator DR parameters are based on *unloaded* measurements; loaded bandwidth will be lower and tau higher.
3. **Retrain at 50 Hz** — Jetson achieves ~49 Hz; policy trained at 100 Hz causes CPG timing mismatch
4. **Orientation noise DR** — add ±3–5° RPY noise to `obs[0:3]` in `pug_env.py`; raw IMU orientation is noisy
5. **Single launch file** — `pug_rl_hw.launch` to bring up drivers + RL node in one command
6. **VE validation** — run SYNLOCO-VE on hardware, compare against wheel odometry baseline

### Future Work: SLowRL (Safe Low-Rank Adaptation)
If zero-shot transfer via Domain Randomization is insufficient, we will implement the **SLowRL** architecture for on-hardware fine-tuning:
1. **Frozen Base Policy**: The weights ($W_0$) trained in simulation are frozen.
2. **LoRA Adapter**: A trainable rank-1 matrix ($A, B$) is attached to the actor's dense layers — ~99% parameter reduction.
3. **Recovery Policy Gate**: A hardcoded filter monitors pitch/roll. If safe bounds are violated, a pre-trained recovery policy briefly takes over.

---

## Pre-Training Open Questions (Resolved)

### 1. Episode length vs. 14-second settling transient ✅ Resolved

**Resolution:** `MAX_STEPS = 1500` (15s at 100 Hz). Episodes run past the 14s transient window.

### 2. Termination threshold vs. observable failure mode ✅ Resolved

**Resolution:** Two-layer defence: `W_ROLL = -3.0` + `W_UPRIGHT = +2.0` provide a continuous gradient; `W_TERMINATE = -20.0` for hard falls.

### 3. Duty factor notation collision (`beta`) ✅ Resolved

**Resolution:** The overloaded field `beta` (discrete gait ID) has been renamed `gait_id` throughout the codebase. The true biomechanical symbol β (stance fraction / duty factor) is now computed dynamically based on the commanded forward velocity, matching the speed-decay findings of Robilliard (2007) and replacing the static Hildebrand (1965) constants.

### 4. Three-gait vs. two-gait parallel CPG ✅ Resolved

**Resolution:** Option B uses a Trot–Walk parallel pair. "Amble" is retained in `GAITS` for the CPG visualiser but is not used in the parallel training architecture (its phase matrix is essentially a slower variant of Walk). The two-gait blending covers the full useful speed range for the ROSpug platform.

### 5. Forward velocity ceiling at ~0.10 m/s ✅ Resolved (Phase 5 v2)

**Resolution:** Trot period reduced 1.00 s → 0.50 s (2 Hz). VecNorm resume bug fixed. Phase 5 v2: eval high 4,059 @ 0.122 m/s.

### 6. IMU reporting zero roll/pitch on hardware ✅ Fixed

**Root cause:** `/ros_robot_controller/imu_raw` sends empty quaternions (w=x=y=z=0). `quat_to_rpy()` returned zeros for all fields, leaving the policy without any orientation signal.

**Fix applied in `pug_rl_node.py`:** When quaternion is all-zeros, roll and pitch are estimated from `atan2(accel)` and a valid quaternion is reconstructed from those angles (using ZYX Euler → quaternion). Both `_rpy` and `_quat` are now updated, so `_build_ve_frame()` receives a correct gravity vector.

### 7. Historical control-frequency mismatch (100 Hz configured, ~50 Hz achieved)

**Root cause:** LSTM inference takes ~14 ms on the Jetson. With 10 ms budgeted per step at 100 Hz, the loop overruns every step, settling at ~49 Hz. The CPG phase advances at double speed relative to what the policy expects.

**Fix planned:** Retrain `pug_env.py` and `train_lstm.py` with `CTRL_HZ=50`, `SUBSTEPS=20`, `MAX_STEPS=750`, `N_STEPS=256`.

---


## Migration to Isaac Sim / Isaac Lab

> **Decision date:** August 2026  
> **Status: Active migration** — CPG-RL LSTM architecture is being ported to Isaac Lab. MuJoCo training (`pug_env.py` + `pug_scene.xml`) remains in the repo as the validated reference baseline.

After completing the MuJoCo-based training pipeline (Phases 1–8, LSTM Phase 1, 3 hardware runs), the decision was made to migrate RL training to **NVIDIA Isaac Sim** running **Isaac Lab** as the RL framework. The **CPG-RL policy architecture, LSTM brain, and hardware deployment pipeline are completely unchanged.** Only the physics backend and training infrastructure are being swapped.

### Why Isaac Sim over MuJoCo MJX (GPU-Accelerated MuJoCo)

Before committing to Isaac Sim, **MuJoCo XLA (MJX)** was trialled as a GPU-acceleration path. MJX was rejected because it introduced more problems than it solved and required degrading the environment to get it to compile at all:

| Issue | MuJoCo MJX | Isaac Sim / Isaac Lab |
|---|---|---|
| **GPU env startup** | 2–40 min XLA JIT compile per session | Seconds — no JIT compilation step |
| **Max env count (full fidelity)** | ~64 (OOM with full LiDAR + CPG warmup) | Thousands — scales linearly with VRAM |
| **LiDAR simulation** | Had to be mocked with JAX constants (stripped from XML) | Native RTX ray tracing, full 60-ray config |
| **API stability** | `jax.device_put_replicated` silently removed in JAX 0.4.30+ | Stable NVIDIA-maintained API, no surprise breakage |
| **CPG warmup** | Had to be removed from `reset()` to reduce compile time | Runs natively, no modification needed |
| **Physics substep rate** | Halved (`PHYS_HZ=200`) to reduce XLA graph unrolling size | Full native rate, no trade-off |
| **Warehouse obstacles** | Had to be stripped from `pug_scene.xml` before loading | Full scene loads natively |
| **Contact model** | MuJoCo soft-constraint — same limitation as CPU MuJoCo | PhysX 5 SDF solver — sharper, more physical contacts |
| **Actuator dynamics** | Manual `timeconst` approximation via XML | `DCMotorActuator` — first-class hardware config |
| **Maintenance risk** | Every JAX/XLA version bump risks silently breaking the pipeline | NVIDIA-backed SDK, stable long-term release cycle |

> **In short:** MJX was a dead-end experiment. Every workaround required to get it compiling (mocked LiDAR, stripped obstacles, halved physics rate, removed CPG warmup, monkey-patched JAX internals) directly degraded environment fidelity — the opposite of what a sim-to-real pipeline needs. Isaac Sim delivers the same GPU parallelism with **no compromises on environment fidelity**.

### Engineering Root Causes (MuJoCo → Isaac Sim)

#### 1. Physics Fidelity — Contact Model

Legged locomotion sim-to-real transfer is dominated by **foot–ground contact accuracy**. MuJoCo uses a **soft-constraint complementarity** contact model (implicit spring-damper). This can generate:
- Foot skating (penetration artefacts) at high `kp` values
- Non-physical bounce during fast leg swing
- Position-dependent stiffness coupling between joints

Isaac Sim runs **NVIDIA PhysX 5** with a **position-based SDF contact solver** and GPU-accelerated rigid body dynamics. PhysX 5's contact model produces sharper ground-reaction force curves, more physical friction cone enforcement, and better handling of multi-contact configurations (e.g., all four feet simultaneously in stance).

> The calf linkage has 0.00168 rad of four-bar backlash (from `hw_characterisation.json`). SDF contacts capture the non-linearity this introduces at toe touchdown better than the MuJoCo complementarity soft-body.

#### 2. Native Massively-Parallel Environments

Isaac Lab allocates **parallel PhysX scenes directly on GPU memory** — no JIT compilation, no graph unrolling. Environment instances do not share a computation graph; each runs an independent rigid-body sim. This means:

- **Startup time:** seconds (vs. minutes for any JAX-based GPU pipeline)
- **Env count:** thousands per GPU with full sensor fidelity
- **Full fidelity:** LiDAR, obstacles, and CPG warmup all included — nothing mocked or stripped
- **Scaling:** linear with GPU VRAM; no third-party compiler constraints

#### 3. First-Class URDF → USD Pipeline

Isaac Sim ingests `isaac_sim_assets/pug.urdf` directly and converts it to **USD (Universal Scene Description)** — NVIDIA's native asset format. Key advantages:

- **Per-link physics materials** (friction, restitution) set declaratively in the USD stage
- **USD Articulation API** exposes per-joint drive stiffness, damping, and armature as first-class properties
- **Persistent USD cache** — asset import runs once, subsequent training launches are instant
- The existing `scripts/xacro_to_urdf.py` pipeline already produces an import-ready URDF with correct physics (1.65 kg base mass, 2.94 Nm limits, 0.8 damping)

#### 4. Isaac Lab `EventManager` — Production Domain Randomization

The custom DR code in `pug_env.py` (CoM perturbation, latency sampling, encoder noise) is replaced by Isaac Lab's **`EventManager`** — a declarative DR configuration system. Benefits:

| DR Parameter | MuJoCo (custom code) | Isaac Lab (EventManager) |
|---|---|---|
| Base mass randomization | `±0.015 m` CoM hack | `mass_range: [1.4, 1.9]` per-episode |
| Motor PD randomization | Not implemented | `stiffness_range`, `damping_range` per joint |
| Latency randomization | Custom ring-buffer in `pug_env.py` | `action_delay_range` native param |
| Friction randomization | Fixed `friction="0.8 0.02 0.01"` | Per-terrain, per-episode from config |
| Push disturbances | Not implemented | `push_robot` event with configurable force |

All DR ranges are sourced directly from `hw_characterisation.json` (actuator bandwidth → τ, RTT measurements → latency range), ensuring the simulation DR is **fully anchored to empirical hardware data**.

#### 5. RTX-Based Physically Accurate LiDAR

Isaac Sim uses **RTX ray tracing** for range sensor simulation. Compared to MuJoCo's geometric rangefinder:

- Physically correct reflectance: glass, specular surfaces return NaN / max range
- Occlusion by thin geometry (table legs, wire bundles) is correctly modelled
- Beam divergence and Gaussian noise are configurable from the MS200 spec sheet
- No mocking required — the full 60-ray configuration runs at native simulation speed

This is critical for the **Phase 3 obstacle course** training goal, where accurate sensor simulation is the bottleneck.

#### 6. Actuator Model — First-Order Filter as Native Config

The HTS-30HS servos have a measured first-order bandwidth of **5.5 Hz** (τ = 0.029 s). In Isaac Lab, this is expressed directly in the actuator config:

```python
# Isaac Lab actuator config (equivalent to MuJoCo timeconst="0.029")
actuator_cfg = DCMotorCfg(
    saturation_effort = 2.94,   # Nm — HTS-30HS stall torque at 12V
    effort_limit      = 2.94,
    velocity_limit    = 10.47,  # rad/s — no-load speed
    stiffness         = 25.0,   # position gain kp (from pug_scene.xml)
    damping           = 0.8,    # Nm·s/rad
    armature          = 0.002,  # kg·m² — rotor inertia
)
```

This replaces the manual `low_pass_filter(tau=0.029)` in `pug_rl_node.py` and the MuJoCo `timeconst` attribute — both of which were approximations. Isaac Lab's `DCMotorActuator` integrates the first-order filter into every physics substep.

### What Is NOT Changing

| Component | Verdict |
|---|---|
| **Coupled Hopf 12-oscillator CPG** | ✅ Unchanged — `visualize_gaits.py` CPG code is reused directly |
| **LSTM Policy: `LSTM(512)→FC(256)→FC(128)`** | ✅ Unchanged — same architecture, same weight format |
| **9-Dim Action Space** | ✅ Unchanged — 8× amplitude deltas + α mixing weight |
| **Multi-Gait Blending (Trot/Walk + shared clock)** | ✅ Unchanged |
| **Observation Space (65-dim)** | ✅ Unchanged — RPY, gyro, vel, joints, actions, cmd, LiDAR, CPG phase |
| **Reward Function** | ✅ Migrated — same terms (`r_lin`, `r_fwd`, `r_upright`, etc.), recalibrated weights |
| **Hardware deployment: Jetson + `pug_rl_node.py`** | ✅ Completely unchanged |
| **Actuator dynamics model in `pug_rl_node.py`** | ✅ Unchanged — Low-pass filter (τ=0.04s) still applies on hardware |
| **`pug_scene.xml` + `pug_env.py` (MuJoCo)** | ✅ Kept as validated reference baseline |

### Migration Checklist

- [x] Generate and validate physics-calibrated `isaac_sim_assets/pug.urdf`
- [x] Cross-validate URDF physics vs. `hw_characterisation.json` (75 checks passed)
- [ ] Import USD into Isaac Lab scene; configure `DCMotorActuator`
- [ ] Port `pug_env.py` Gymnasium environment to `IsaacLabEnv` base class
- [ ] Port CPG controller (`visualize_gaits.py`) as Isaac Lab environment plugin
- [ ] Configure `EventManager` DR from `hw_characterisation.json` parameters
- [ ] Run 1M-step baseline LSTM training; compare reward curve to MuJoCo Phase 8

---

## Key References

| Resource | Purpose |
|---|---|
| **Visual CPG-RL** (`papers/`) | PMTG architecture, LSTM latency catastrophe, exponential reward shaping |
| **SYNLOCO** (`papers/`) | CPG + RL hybrid locomotion framework; basis for SYNLOCO-VE |
| **SYNLOCO-VE** (`papers/`) | Neural velocity estimator architecture (3-layer MLP, ELU, Section 4.2) |
| **SLowRL** (`papers/`) | Safe Low-Rank Adaptation for on-hardware fine-tuning (Rank-1 adapters, Recovery Policy) |
| Su et al. 2024 — *Drones 8, 323* | Coupled Hopf oscillator concept for 12-oscillator quadruped leg-phase network |
| **Gait characterisation and classification in horses** (`papers/`) | Biomechanical ground truth: duty factor decays dynamically with speed |
| Sprowitz et al. — *Oncilla Robot* (Frontiers 2018) | AA-amp and ASL turning strategies |
| Bellegarda & Ijspeert 2022 — *IROS* | PMTG: RL modulating CPG oscillator setpoints directly |
| [Hiwonder ROSpug Wiki](https://wiki.hiwonder.com/projects/ROSPug/en/latest/) | Physical robot documentation |
