# ROSpug RL — Technical Reference

> Detailed documentation for the MuJoCo simulation, CPG controller, IMU stabilisation, multi-gait blending, and RL pipeline design.  
> **Status: Phase 5 in progress — 5M+ total training steps across 5 runs. Best eval reward 3,889 (step 1.54M of phase4). 100% survival rate. CPG Trot period reduced to 0.50s for higher stride frequency.**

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
  - **Fix for `mmap` build errors**: use `apt-get update -o APT::Sandbox::User=root` (already in Dockerfile.train)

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
- [x] **Warehouse obstacles**: perimeter walls + internal baffles (used in Phase 3+ training)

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
# Fresh run from scratch
python3 pug_rl/train_ppo.py --run-name my_run --timesteps 1000000

# Resume from a checkpoint (recommended)
python3 pug_rl/train_ppo.py \
    --resume pug_rl/runs/mixed_phase4_speed/best_model.zip \
    --timesteps 2000000 \
    --run-name mixed_phase5_cpg \
    --lr 5e-5

# Resume WITHOUT carrying over old VecNormalize stats (use after reward function changes)
python3 pug_rl/train_ppo.py \
    --resume pug_rl/runs/mixed_phase4_speed/best_model.zip \
    --timesteps 2000000 \
    --run-name mixed_phase5_cpg \
    --lr 5e-5 \
    --no-norm

# ── Evaluate Best Model ─────────────────────────────────────────
# Headless telemetry — pass the run DIRECTORY (not the .zip path)
python3 pug_rl/eval_policy.py \
    --run pug_rl/runs/mixed_phase4_speed \
    --episodes 3 --vx 0.3 --vy 0.0 --yaw 0.0

# Live 3D viewer (requires X11: run xhost +local:docker on host first)
python3 pug_rl/eval_policy.py \
    --run pug_rl/runs/mixed_phase4_speed \
    --episodes 1 --vx 0.3 --vy 0.0 --yaw 0.0 --live

# Save MP4 video (requires imageio[ffmpeg] installed in image)
python3 pug_rl/eval_policy.py \
    --run pug_rl/runs/mixed_phase4_speed \
    --episodes 1 --vx 0.3 --vy 0.0 --yaw 0.0 --video

# ── TensorBoard ─────────────────────────────────────────────────
tensorboard --logdir pug_rl/runs --host 0.0.0.0 --port 6006
```

> **Important:** `eval_policy.py` expects `--run <run_directory>` (the folder path, not the `.zip` file).
> It automatically loads `best_model.zip` and `vecnormalize.pkl` from that directory.
> Do **not** pass `best_model.zip` directly — you will get a `FileNotFoundError`.

**Command velocity limits** (Phase 4 trained range):

| Parameter | Min | Max |
|---|---|---|
| `--vx` (forward) | −0.1 m/s | **+0.6 m/s** |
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

**Critical rule:** If you significantly change the reward function (e.g., change σ), you must either:
1. Use `--no-norm` to start fresh normalisation stats, **or**
2. Accept that the first ~200k steps will be miscalibrated (rewards appear better or worse than they are)

The Phase 4 collapse was caused by resuming with old VecNormalize stats after tightening σ from 0.25 → 0.08.

---

## Training History (All Runs)

| Run | Cumulative Steps | Best Eval Reward | CMD_VX_RANGE | σ | Key Changes |
|---|---|---|---|---|---|
| `mixed_phase2_run1` | 1M | ~3,702 | (−0.3, +0.4) | 0.25 | Baseline mixed-gait blending |
| `mixed_phase2_run1_continued` | 2M | ~3,909 | (−0.3, +0.4) | 0.25 | Resume only |
| `mixed_phase3_fast` | 3M | ~3,895 | (−0.1, +0.6) | 0.25 | Wider CMD_VX, W_FWD_VEL → 2.5 |
| `mixed_phase4_speed` | 4M | **3,889 ± 321** (step 1.54M) | (−0.1, +0.6) | 0.08 → 0.15 | σ=0.08 caused collapse; reverted to 0.15 |
| `mixed_phase5_cpg` | 6M | — | (−0.1, +0.6) | 0.15 | **Trot period 0.50s**, lr=5e-5 |

> **Current best model:** `runs/mixed_phase4_speed/best_model.zip` (eval reward 3,889 ± 321, step 1,540,000)

> **Rollout vs. Eval in Phase 4:** `rollout/ep_rew_mean` peaked at 1,920 then collapsed to 46 at ~2.15M steps due to VecNormalize stat mismatch. The `EvalCallback` `best_model.zip` was saved before the collapse. Always inspect `evaluations.npz` for the true best checkpoint.

---

## Known Limitation: Forward Velocity Ceiling

After 4M+ training steps, the robot consistently achieves only **~0.10 m/s average** forward velocity (displacement ~1.3–1.5 m over 15s) when commanded 0.30 m/s. This is **not a reward shaping or training budget problem** — it was a physical constraint imposed by the CPG stride frequency.

**Root cause:** The residual RL policy can only modulate **amplitude** (how far each leg swings), not the **stride rate** (how fast the legs cycle). At the old Trot period of 1.00 s (1 Hz), the maximum achievable velocity was physically ~0.10–0.15 m/s.

**Fix applied in Phase 5:** Trot period reduced **1.00 s → 0.50 s** (2 Hz), doubling the stride frequency ceiling.

```python
# In GAITS dict in visualize_gaits.py (already applied):
{'gait_id': 1, 'name': 'Trot', 'period': 0.50, ...}
```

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

**Resolution:** Two-layer defence: `W_ROLL = -3.0` + `W_UPRIGHT = +2.0` provide a continuous gradient; `W_TERMINATE = -20.0` for hard falls.

### 3. Duty factor notation collision (`beta`) ✅ Resolved

**Resolution:** The overloaded field `beta` (discrete gait ID) has been renamed `gait_id` throughout the codebase. The true biomechanical symbol β (stance fraction / duty factor) is now a separately named `duty_factor` field in the `GAITS` dictionary, drawn from Hildebrand (1965).

### 4. Three-gait vs. two-gait parallel CPG ✅ Resolved

**Resolution:** Option B uses a Trot–Walk parallel pair. "Amble" is retained in `GAITS` for the CPG visualiser but is not used in the parallel training architecture (its phase matrix is essentially a slower variant of Walk). The two-gait blending covers the full useful speed range for the ROSpug platform.

### 5. Forward velocity ceiling at ~0.10 m/s ✅ Resolved (Phase 5)

**Resolution:** Root cause identified as CPG stride frequency being too low (Trot = 1 Hz). Fixed by reducing Trot period from 1.00 s → 0.50 s. Phase 5 training in progress to validate the fix.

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
