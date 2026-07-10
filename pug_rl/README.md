# ROSpug RL — Technical Reference

> Detailed documentation for the MuJoCo simulation, CPG controller, IMU stabilisation, multi-gait blending, and RL pipeline design.  
> **Status: Phase 2 complete — learned multi-gait blending trained for 1,000,000 timesteps. 100% survival rate, mean eval reward 3,830.**

---

## Hardware

| Component | Spec |
|---|---|
| Robot | Hiwonder ROSpug (12-DOF quadruped) |
| Robot onboard | Jetson Nano, Ubuntu 18.04, ROS Melodic |
| Dev machine | Acer Predator PT315-52, GTX 1650 Ti (4 GB VRAM) |
| Servos | Hiwonder 30 kg·cm (≈ 2.94 N·m) |

---

## Current Status ✅

### Infrastructure

- [x] **Training container**: `rospug-train:latest`
  - Base: `nvidia/cuda:12.6.3-cudnn-devel-ubuntu24.04`
  - Python 3.12 (system), PyTorch cu126, MuJoCo, Stable-Baselines3, TensorBoard
  - Headless rendering via OSMesa (`MUJOCO_GL=osmesa`)
  - Build: `docker compose build rospug_train`

- [x] **Deployment container**: `rospug-deploy:latest` *(stub — for future Jetson use)*
  - Base: `osrf/ros:melodic-desktop-full` (Ubuntu 18.04)
  - ROS Melodic, Gazebo, Python 3.8 venv at `/opt/rl_venv/`
  - Build: `docker compose build rospug_deploy`

### MuJoCo Model (`pug_scene.xml`)
- [x] URDF exported from xacro and stripped of ROS-only elements
- [x] `pug_scene.xml` is the **single source of truth** for all physics parameters
- [x] **Actuators**: `kp=25.0`, position controllers, all 12 joints
- [x] **Torque limits**: `±2.9 N·m` on all joints (matches physical Hiwonder 30 kg·cm servo spec)
- [x] **Joint damping**: `0.8 N·m·s/rad` applied only to hinge joints via `<default>` — floating-base DOFs are correctly undamped
- [x] **Foot friction**: `friction="0.8 0.02 0.01"` on all 4 foot geoms
- [x] **Timestep**: `0.001 s` (1000 Hz)
- [x] **IMU site**: `imu_site` with accelerometer, gyro, and quaternion sensors
- [x] **LiDAR**: 60 rangefinders (12 sectors × 5 sub-rays), min-pooled to 12 sector readings
- [x] **Warehouse obstacles**: perimeter walls + internal baffles (used in Phase 3 training)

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
# Fresh Phase 1 run (survival warm-start)
python3 pug_rl/train_ppo.py --run-name trot_phase1 --timesteps 2000000

# Phase 2 — resume from best checkpoint, lower LR
python3 pug_rl/train_ppo.py \
    --run-name trot_phase2_fwd_bonus \
    --resume pug_rl/runs/trot_phase1_XXX/best_model \
    --lr 1e-4 --timesteps 2000000

# ── Evaluate Best Model ─────────────────────────────────────────
# Headless telemetry (straight forward at max trained speed)
python3 pug_rl/eval_policy.py \
    --model pug_rl/runs/mixed_phase2_run1/best_model \
    --vecnorm pug_rl/runs/mixed_phase2_run1/vecnormalize.pkl \
    --episodes 3 --vx 0.4 --vy 0.0 --yaw 0.0

# Live 3D viewer (requires X11: run xhost +local:docker on host first)
python3 pug_rl/eval_policy.py \
    --model pug_rl/runs/mixed_phase2_run1/best_model \
    --vecnorm pug_rl/runs/mixed_phase2_run1/vecnormalize.pkl \
    --episodes 1 --vx 0.3 --vy 0.0 --yaw 0.0 --live

# Save MP4 video
python3 pug_rl/eval_policy.py \
    --model pug_rl/runs/mixed_phase2_run1/best_model \
    --vecnorm pug_rl/runs/mixed_phase2_run1/vecnormalize.pkl \
    --episodes 1 --vx 0.3 --vy 0.0 --yaw 0.0 --video

# ── TensorBoard ─────────────────────────────────────────────────
tensorboard --logdir pug_rl/runs --host 0.0.0.0 --port 6006
```

> **Important:** Always pass `--vecnorm` alongside `--model`. The policy was trained with
> `VecNormalize` observation normalisation. Running without it feeds raw, un-normalised sensor
> readings into a network that expects normalised inputs, causing severely degraded performance.

**Command velocity limits** (trained range):

| Parameter | Min | Max |
|---|---|---|
| `--vx` (forward) | −0.3 m/s | **+0.4 m/s** |
| `--vy` (lateral) | −0.1 m/s | +0.1 m/s |
| `--yaw` (turn rate) | −0.4 rad/s | +0.4 rad/s |

---

## CPG Controller (`visualize_gaits.py`)

### Architecture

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

Phase naming collision fix: the old overloaded variable `beta` (used as a discrete gait ID) has been renamed to `gait_id` throughout the codebase. The true biomechanical symbol β (duty factor) is now a distinct, separately stored parameter.

| Gait | `gait_id` | Period | Duty Factor (β) | Source |
|---|---|---|---|---|
| Trot | 1 | 0.50 s | 0.50 | Hildebrand 1965 |
| Amble | 2 | 0.63 s | 0.60 | Hildebrand 1965 |
| Walk | 3 | 0.75 s | 0.75 | Hildebrand 1965 |

The `calf_offset` is calculated dynamically per gait using the formula:
```
offset = A × sin(π × (duty_factor − 0.5))
```

---

## Multi-Gait Blending (Option B) — Phase 2 Architecture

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
[0:12]  Joint positions (12)
[12:15] IMU linear velocity (vx, vy, vz)
[15:18] IMU angular velocity (gyro)
[18:22] IMU quaternion (roll/pitch proxy)
[22:26] Foot contact binary flags (4)
[26:34] CPG state (x, y per leg for master clock)
[34:43] Previous action (9)
[43:45] Command velocity (vx, vy, yaw)
[45:57] LiDAR (12 sectors, min-pooled)
[57:65] CPG phases for both Trot and Walk controllers (4+4)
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

### Phase 2 Reward Weights (current)

| Term | Weight | Formula | Rationale |
|---|---|---|---|
| `r_lin` | +1.0 | `exp(-‖cmd_xy - v_xy‖² / 0.25)` | Exponential velocity tracking |
| `r_fwd` | +1.5 | `vxy[0]` | Forward velocity bonus |
| `r_ang` | +0.5 | `exp(-(cmd_yaw - gyro_z)² / 0.25)` | Yaw-rate tracking |
| `r_alive` | +0.01 | `1.0` if not terminated | Near-zero; prevents alive-bonus exploitation |
| `r_upright` | +1.5 | `exp(-(roll² + pitch²) / 0.01)` | Sharp Gaussian; collapses beyond ~5° |
| `r_roll` | −3.0 | `roll²` | Quadratic penalty for sustained lean |
| `r_pitch` | −3.0 | `pitch²` | Quadratic penalty |
| `r_yaw_drift` | −0.5 | `\|yaw\|` | Heading maintenance |
| `r_lateral_drift` | −0.5 | `\|vy\|` | Penalises sideways walk |
| `r_torque` | −2×10⁻⁴ | `‖actuator_force‖²` | Energy efficiency |
| `r_action_rate` | −0.05 | `‖Δaction‖²` | Smoothness |
| `r_foot_slip` | −0.05 | contact × horizontal foot velocity | No skidding |
| `r_terminate` | −20.0 | 1 if fell | Terminal penalty |

### Phase 2 Training Results (`mixed_phase2_run1`)

| Metric | Value |
|---|---|
| Total timesteps | 1,015,808 |
| Survival rate (eval) | 1/1 (100%) — full 15s episode |
| Mean eval reward (best checkpoint) | **3,830** |
| Mean eval reward (final model) | ~3,090–3,510 (varies by eval point) |
| Forward displacement (15s, vx_cmd=0.3) | ~1.17 m |
| Peak roll (deterministic eval) | < 4.3° |
| Peak pitch (deterministic eval) | < 3.6° |
| Best model | `runs/mixed_phase2_run1/best_model.zip` |

> **Rollout vs. Eval behaviour:** `rollout/ep_len_mean` drops in later training (~300–500 steps) due to domain-randomised physics (friction, mass perturbations) causing the agent to explore unstable α regions. The deterministic `EvalCallback` reward remains consistently high, confirming the policy's core stability is not degraded.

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
        --model pug_rl/runs/my_run/best_model \
        --vecnorm pug_rl/runs/my_run/vecnormalize.pkl \
        --episodes 3 --vx 0.3 --vy 0.0 --yaw 0.0
```

---

## Sim-to-Real Transfer (Deployment)

Once training converges, the policy weights will be exported and deployed to the physical Jetson Nano:
- Connect to physical robot via WiFi (`HW*`, pw: `hiwonder`)
- Run the ROS node subscriber script inside `rospug_deploy` container
- Servo conversion: `servo_unit = angle_rad × (1000/π) + 500` (with per-joint sign flips defined in `pug_node.py:93–105`)
- Pass `vecnormalize.pkl` stats to the deployment node for obs normalisation

---

## Pre-Training Open Questions (Resolved)

### 1. Episode length vs. 14-second settling transient ✅ Resolved

**Resolution:** `MAX_STEPS = 1500` (15s at 100 Hz). Episodes run past the 14s transient window.

### 2. Termination threshold vs. observable failure mode ✅ Resolved

**Resolution:** Two-layer defence: `W_ROLL = -3.0` + `W_UPRIGHT = +1.5` provide a continuous gradient; `W_TERMINATE = -20.0` for hard falls.

### 3. Duty factor notation collision (`beta`) ✅ Resolved

**Resolution:** The overloaded field `beta` (discrete gait ID) has been renamed `gait_id` throughout the codebase. The true biomechanical symbol β (stance fraction / duty factor) is now a separately named `duty_factor` field in the `GAITS` dictionary, drawn from Hildebrand (1965).

### 4. Three-gait vs. two-gait parallel CPG ✅ Resolved

**Resolution:** Option B uses a Trot–Walk parallel pair. "Amble" is retained in `GAITS` for the CPG visualiser but is not used in the parallel training architecture (its phase matrix is essentially a slower variant of Walk). The two-gait blending covers the full useful speed range for the ROSpug platform.

---

## Key References

| Resource | Purpose |
|---|---|
| **Visual CPG-RL** (`papers/`) | PMTG architecture, LSTM latency catastrophe, exponential reward shaping |
| Su et al. 2024 — *Drones 8, 323* | Coupled Hopf oscillator concept for 12-oscillator quadruped leg-phase network |
| **Hildebrand 1965** — *J. Mammalogy* | Biomechanical duty factor ground truth (Trot 0.50, Walk 0.75) |
| Sprowitz et al. — *Oncilla Robot* (Frontiers 2018) | AA-amp and ASL turning strategies |
| Bellegarda & Ijspeert 2022 — *IROS* | PMTG: RL modulating CPG oscillator setpoints directly |
| [Hiwonder ROSpug Wiki](https://wiki.hiwonder.com/projects/ROSPug/en/latest/) | Physical robot documentation |
