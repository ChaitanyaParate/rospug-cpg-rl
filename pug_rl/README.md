# ROSpug RL — Technical Reference

> Detailed documentation for the MuJoCo simulation, CPG controller, IMU stabilisation, turning strategies, and RL pipeline design.  
> **Status: Phase 2 PPO training complete.** The policy successfully tracks forward velocity with < 1.5° roll/pitch.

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
- [x] **Torque limits**: `±2.9 N·m` on all joints
- [x] **Joint damping**: `0.8 N·m·s/rad` applied only to hinge joints via `<default>`
- [x] **Foot friction**: `friction="0.8 0.02 0.01"` on all 4 foot geoms
- [x] **Timestep**: `0.001 s` (1000 Hz); safety margin 2.1× Nyquist ✅
- [x] **IMU site**: `imu_site` with accelerometer, gyro, quat, linvel sensors on base_link
- [x] **Symmetrisation**: masses, inertias, and joint axes symmetrised to eliminate CAD-export drift
- [x] **LiDAR**: 60 rangefinders (12 sectors × 5 sub-rays), min-pooled in `pug_env.py` to 12-dim observation to match Oradar MS200 hardware behaviour
- [x] **Tracking camera**: `<camera name="track" mode="trackcom"/>` on base_link for video rendering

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
docker compose run --rm rospug_train bash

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

# ── Policy Evaluation ─────────────────────────────────────────
# Headless telemetry
python3 pug_rl/eval_policy.py \
    --run pug_rl/runs/trot_phase2_fwd_bonus \
    --episodes 3 --vx 0.3 --vy 0.0 --yaw 0.0

# Live 3D viewer (requires X11: run xhost +local:docker on host first)
python3 pug_rl/eval_policy.py \
    --run pug_rl/runs/trot_phase2_fwd_bonus \
    --episodes 3 --vx 0.3 --vy 0.0 --yaw 0.0 --live

# Save MP4 video of episode 1
python3 pug_rl/eval_policy.py \
    --run pug_rl/runs/trot_phase2_fwd_bonus \
    --episodes 1 --vx 0.3 --vy 0.0 --yaw 0.0 --video
# Video is saved to pug_rl/runs/<run_name>_ep1.mp4
# Note: requires imageio[ffmpeg] — installed automatically in container

# ── TensorBoard ───────────────────────────────────────────────
tensorboard --logdir pug_rl/runs --host 0.0.0.0 --port 6006
```

---

## CPG Controller (`visualize_gaits.py`)

### Architecture

Coupled Hopf oscillator concept adapted from Su et al. 2024 (*Drones 8, 323*).

Each oscillator `i` follows:

```
ẋᵢ = αᵢ(Aᵢ² − rᵢ²)xᵢ − ωᵢyᵢ + Σⱼ kᵢⱼ[cos(φᵢⱼ)xⱼ − sin(φᵢⱼ)yⱼ]
ẏᵢ = αᵢ(Aᵢ² − rᵢ²)yᵢ + ωᵢxᵢ + Σⱼ kᵢⱼ[sin(φᵢⱼ)xⱼ + cos(φᵢⱼ)yⱼ]
```

All oscillators run as **unit oscillators** (`A=1`). Physical amplitude is applied downstream during the joint command mapping, which prevents chaotic phase drift from amplitude mismatches in the coupling ODE.

### Key Design Decisions

| Decision | Rationale |
|---|---|
| Unit oscillator (`A=1`) | Decouples phase synchronisation from physical amplitude; prevents chaotic limit-cycle drift |
| Binary adjacency matrix `adj` | Prevents `cos(φ=0)=1` from densely coupling unconnected joints |
| Hip oscillators **decoupled by default** | Hip nodes are not in the coupling graph unless `--turn-strategy aa` is active; prevents them from perturbing the thigh limit cycle |
| Calf lags thigh by `π/2` | Verified by fitting `a·cos(ωt)+b·sin(ωt)` to state trajectories; calf peak occurs 1/4 cycle AFTER thigh peak, ensuring the foot clears the ground before the thigh swings forward |
| Half-wave rectification on calf | `ctrl_calf = max(0, A·θ_calf − offset)` creates a ~60% stance duty cycle |
| `set_gait()` does NOT re-seed oscillator state | Allows smooth gait transitions without phase discontinuity; only rebuilds `_cos_inter`/`_sin_inter` coupling matrices |

### Gaits

| Gait | β | Period | Phase pattern |
|---|---|---|---|
| Trot | 1 | 1.0 s | LF+RB in-phase, RF+LB anti-phase (diagonal pairs) |
| Amble | 2 | 1.26 s | Sequential: RF(0°) → LB(90°) → LF(180°) → RB(270°) |
| Walk | 3 | 1.44 s | Sequential lateral (same as Amble, slower frequency) |

### Verified Performance (Trot, headless, 10 s, no resets)

```
T=1s  X=0.02m | T=5s  X=0.41m | T=10s X=0.96m
Net: ~9.5 cm forward/gait cycle, linear and monotonic
```

---

## IMU Closed-Loop Stabilisation

Roll and pitch angles are extracted from the simulated `imu_quat` quaternion sensor every physics step and used to modulate CPG output via two independent proportional terms.

### Pitch Stabilisation (`k_pitch`)

Modulates the **calf stance offset** (leg rest-extension) differentially between front and rear legs:

```
if nose-down (pitch > 0):
    front legs offset += k_pitch × pitch   ← extend front legs (raise chest)
    rear  legs offset -= k_pitch × pitch   ← retract rear legs (drop hips)
```

### Roll Stabilisation (`k_roll`)

Injects a **DC hip-joint offset** (`hip_base`) to widen the base of support on the falling side:

```
ctrl[i_hip] = hs × (curr_hip_amp × θ[i_hip]) + hip_base
                                                 ↑ DC term only; k_roll acts here
```

`hip_base = ±k_roll × roll` — left legs get `−k_roll × roll`, right legs get `+k_roll × roll`.

> **Important:** `hip_base` is a DC bias. `curr_hip_amp × θ` is zero-mean over a full gait cycle. `Δhip_amp` **cannot substitute** for the DC correction `k_roll` provides — a zero-mean oscillation cannot produce a sustained DC lean. However, both channels influence roll, the physical quantity that will appear in the RL reward. Any reward term penalising roll RMS or roll variance couples these two channels through the shared state: the effective roll dynamics the policy experiences during training depend on `k_roll` being active. This is not mechanism-level redundancy, but it is real interaction through the reward landscape. Tuning one changes the loss surface the other operates on.

### Tuned Defaults (from simulation sweep)

| Gait | `k_pitch` | `k_roll` | Evidence |
|---|---|---|---|
| Trot | 1.5 | −0.4 | Multi-condition sweep + 20s rolling-mean trace + zero-disturbance replication |
| Amble | 1.5 | −0.4 | Single 3s run vs baseline; not multi-condition validated |
| Walk | 1.5 | −0.4 | Single 3s run vs baseline; not multi-condition validated |

Amble/Walk rows used the same gains as Trot (which were validated rigorously) and showed comparable reduction in one run each. They have not been through the same multi-condition experiment chain as Trot. Do not treat them as equal-confidence entries. Override with `--k-pitch` / `--k-roll`.

### Experimental Validation (roll authority of hip amplitude split)

A controlled experiment tested whether the 8-dim RL action space's per-leg `curr_hip_amp` deltas could substitute for `k_roll` during training (the "masking" question):

- **AA turn strategy** (front-back amplitude split): produces yaw via stance-asymmetry loading. Zero measurable effect on roll (< 0.15° mean change, 20s). **Not a roll actuator.**
- **Left-right amplitude split** (independent per-leg, the RL pattern): shifts the gait's stable roll limit cycle to ±5.8° RMS from ±0.5°. Has directional roll authority, but through oscillation-envelope displacement, not DC correction. Cannot substitute for `k_roll`.
- **Conclusion**: `Δhip_amp` cannot substitute for `k_roll`. Keep `k_roll` during RL training. See reward-coupling caveat above.

**Resolved: L/R split asymmetry — disturbance vs. gait structure (E-nodist, 20s)**

An earlier experiment with +Y lateral force showed 8% RMS increase for left split vs 45% for right split. Without any external disturbance:

| Window | Baseline | Left split | Right split |
|---|---|---|---|
| t=0–2s | 4.53° | — | 5.69° (+26%) |
| t=2–8s | 3.71° | — | 5.40° (+46%) |
| t=8–14s | 3.67° | — | 5.37° (+46%) |
| t=14–16s | 3.67° | — | 4.95° (+35%) |
| t=15–19.5s | 3.68° | — | 4.08° (+11%) ← narrows |
| Final-2s RMS | 3.71° | 3.99° (+8%) | 3.97° (+7%) |

The right split's early-window RMS is ~42% elevated versus baseline (0–14s), narrowing to within ~11% of baseline in the final 4–5 seconds. Left split's final-2s RMS matches baseline (+8%), confirming near-symmetry at steady state.

The original "mostly disturbance artifact" conclusion holds for steady-state: the large 8% vs 45% gap from the forced experiment does not appear in the undisturbed final window. However, the **full-trial asymmetry is real**: full-trial RMS is right split 5.17°, left 4.06°, baseline 3.81°. The right-direction split excites an elevated roll mode across the first 14+ seconds of the trial; the mechanism is not explained by this data.

**Training implication**: if RL episodes are shorter than ~15s (common in locomotion RL), a policy exploring right-direction `Δhip_amp` will spend most of its episodes in the elevated-roll regime (42% above baseline), not the settled tail the final-2s metric describes. This is a concrete input to episode-length and reward-tolerance design. Logs: `logs/roll_Enodist_*.txt`.

---

## Turning Strategies

Both strategies are implemented as **additive modifiers** to the CPG output. The base gait is not modified when `--turn-strategy none` (default).

### Strategy 1: AA-amp (Adductor/Abductor Amplification)

Activates the hip oscillators and drives them in-phase with the thighs. Front and rear legs get opposite-sign hip commands, creating a lateral pivot.

```
a_l,AA = -λ · Δψ_yaw,des · AA_MAX · ramp(t)

where λ = +1 for {LF, RF}, λ = -1 for {LH, RH}
and AA_MAX = 0.15 rad (verified stable upper bound)
and ramp(t) = min(1.0, t / 2.0)   # 2-second linear ramp-in
```

- **Turning radius**: ~medium arc, forward speed maintained
- **Headless result** (10 s, `--turn-rate 1.0`): **−56° yaw**, 0 resets
- **Best for**: smooth turning on flat terrain, preserving forward speed
- **Note**: AA strategy uses a front-back split (λ), which is a yaw-inducing pattern. It has negligible effect on roll.

### Strategy 2: ASL (Asymmetric Stride Length)

Shortens the stride amplitude of the inside legs while keeping outside legs at full stride — equivalent to a differential drive.

```
A_l,inside *= (1.0 − min(0.7, |Δψ|) · ramp(t))
```

- **Turning radius**: very small (can approach on-spot rotation)
- **Headless result** (10 s, `--turn-rate 1.0`): **+81.5° yaw**, 0 resets
- **Best for**: sharp turns, uneven terrain (no lateral foot movement)
- **Trade-off**: higher forward speed loss than AA

### Strategy 3: Tank (Skid-Steer Spin)

Inverts the stride direction of the inside legs so they walk backward, while adding AA hip splay to allow the feet to step in an arc (preventing lateral friction binding). This produces true on-the-spot rotation with zero forward velocity.

```
A_thigh,inside *= (1.0 − 2.0 · |Δψ| · ramp(t))
A_hip = -λ · Δψ_yaw,des · AA_MAX · ramp(t)
```

- **Turning radius**: 0 (spins perfectly in place)
- **Headless result** (10 s, `--turn-rate 1.0`): **+105.8° yaw**, **-0.013m X displacement**, 0 resets
- **Best for**: turning in tight spaces (e.g., inside the warehouse maze)

---

## RL Action Space Design

The RL agent modulates the CPG rather than commanding raw joint angles. This PMTG (Policies Modulating Trajectory Generators) approach exploits the CPG's stable cyclic prior, reducing the dimensionality the policy must explore from scratch.

### Phase 1 Action Space: 8-dim CPG modulation

```
Action ∈ ℝ⁸:
  [Δthigh_lf, Δthigh_lb, Δthigh_rf, Δthigh_rb]  ← per-leg stride amplitude deltas
  [Δhip_lf,   Δhip_lb,   Δhip_rf,   Δhip_rb  ]  ← per-leg lateral splay amplitude deltas
```

These map directly onto `curr_thigh_amp` and `curr_hip_amp` inside `GaitVisualizer.step()`.  
No code restructuring is needed — RL injects before the `ctrl[i_hip]` and `ctrl[i_thigh]` lines.

### Phase 2: Add global frequency `Δω` (dim 9)

Add once the 8-dim policy converges. `self.omega` already exists as a single knob in `CPGController`.

### Phase 3: Phase residuals `Δφ` (deferred)

`_build_phi()` currently takes a discrete `beta ∈ {1,2,3}` and uses hardcoded phase dicts.
To support per-leg `Δφ`, generalise to `phi_vec = base_phase[gait] + delta_phi` and rebuild
`_cos_inter`/`_sin_inter` from that vector each RL step. This is a real code change but not urgent.
`set_gait()` already does **not** re-seed oscillator state (see line 182 comment), so the coupling-matrix
rebuild can be done each RL step without disrupting the ODE trajectory.

### IMU during training

| Gain | During training | Rationale |
|---|---|---|
| `k_pitch=1.5` | **Keep** | Only modulates calf offset — not in the 8-dim action space, no conflict |
| `k_roll=−0.4` | **Keep** | DC hip bias; `Δhip_amp` (zero-mean oscillation) cannot substitute it, so there is no gradient masking |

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

### Friction

MuJoCo takes the **element-wise maximum** of contacting geoms' friction unless a `<pair>` or priority is set. Friction is therefore set explicitly on all four foot geoms:

```xml
<geom name="lf_foot" ... friction="0.8 0.02 0.01"/>
```

Sliding = 0.8, Torsional = 0.02, Rolling = 0.01 — consistent across all feet.

---

## Reproduce From Scratch

```bash
# 1. Clone
git clone <repo_url> && cd rospug_ws

# 2. Build the training image
docker compose build rospug_train

# 3. Enter the training container
docker compose run --rm rospug_train bash

# 4. Inside the container — run gait visualiser
cd ~/pug_ws
python3 pug_rl/visualize_gaits.py --gait trot
```

---

## Sim-to-Real Transfer (Deployment)

Once training converges, the policy weights will be exported and deployed to the physical Jetson Nano:
- Connect to physical robot via WiFi (`HW*`, pw: `hiwonder`)
- Run the ROS node subscriber script inside `rospug_deploy` container
- Servo conversion: `servo_unit = angle_rad × (1000/π) + 500` (with per-joint sign flips defined in `pug_node.py:93–105`)

---

## Reward Function Design (`pug_env.py`)

The reward function evolved across two training phases:

### Phase 2 Reward Weights (current)

| Term | Weight | Formula | Rationale |
|---|---|---|---|
| `r_lin` | +1.0 | `exp(-‖cmd_xy - v_xy‖² / 0.25)` | Exponential velocity tracking (smoother gradient than L2; from Visual CPG-RL) |
| `r_fwd` | +1.5 | `vxy[0]` | Linear forward velocity bonus — penalises stationary "lazy" optima |
| `r_ang` | +0.5 | `exp(-(cmd_yaw - gyro_z)² / 0.25)` | Yaw-rate tracking |
| `r_alive` | +0.01 | `1.0` if not terminated | Near-zero; prevents alive bonus from dominating |
| `r_upright` | +1.5 | `exp(-(roll² + pitch²) / 0.01)` | Sharp Gaussian; peaks at 1.0 when perfectly level, collapses beyond ~5° |
| `r_roll` | −3.0 | `roll²` | Quadratic penalty — penalises sustained lateral lean |
| `r_pitch` | −3.0 | `pitch²` | Quadratic penalty |
| `r_torque` | −2×10⁻⁴ | `‖actuator_force‖²` | L2 torque regularisation |
| `r_action_rate` | −0.05 | `‖Δaction‖²` | Smoothness penalty |
| `r_foot_slip` | −0.05 | contact × horizontal foot velocity | Penalises skidding feet |
| `r_terminate` | −20.0 | 1 if fell | Terminal penalty |

> **Key insight from E-nodist experiments:** The `r_roll` quadratic penalty is essential. Without it, a policy exploring right-direction `Δhip_amp` can sit in a ~5° RMS elevated roll regime for 14+ seconds without triggering any termination or gradient signal. `W_ROLL = -3.0` ensures that a 5° sustained roll produces ~−0.015/step → ~−22.5 over 1500 steps, a meaningful fraction of the max velocity reward.

### Phase 2 Training Results

| Metric | Value |
|---|---|
| Survival rate | 3/3 episodes (100%) |
| Forward displacement (15s, vx_cmd=0.3) | 1.46m — 1.52m |
| Peak roll | < 1.5° throughout episode |
| Peak pitch | < 0.5° throughout episode |
| Lateral drift | < 0.12m over 15s |

---

## Pre-Training Open Questions (Resolved)

These questions were raised before training and are now answered:

### 1. Episode length vs. 14-second settling transient ✅ Resolved

**Resolution:** We use `MAX_STEPS = 1500` (15s at 100 Hz). This puts episodes past the 14s transient window so the policy sees the settled regime. The `r_roll = −3.0 × roll²` quadratic penalty provides a strong gradient signal even during the transient.

### 2. Termination threshold vs. observable failure mode ✅ Resolved

**Resolution:** Two-layer defence:
1. `W_ROLL = -3.0`, `W_UPRIGHT = +1.5` with a sharp `exp(-err/0.01)` Gaussian provide a continuous reward gradient strong enough to prevent the policy from settling into the 5° elevated-roll regime.
2. `W_TERMINATE = -20.0` terminal penalty if the robot falls (height < threshold).

### 3. Post-training sanity check — Baseline Roll Numbers

| Metric | Baseline (CPG only) | Phase 2 Policy |
|---|---|---|
| Full-trial RMS (20s, no disturbance) | 3.81° | < 1.5° |
| Peak roll during trot | ~10.7° (right split + disturbance) | < 1.5° |

The RL policy learned to avoid the elevated-roll regime entirely — confirming the roll reward was strong enough.

---

## Key References

| Resource | Purpose |
|---|---|
| **Visual CPG-RL** (`papers/`) | PMTG architecture, LSTM latency catastrophe, exponential reward shaping, MLP-vs-LSTM recommendation |
| Su et al. 2024 — *Drones 8, 323* | Coupled Hopf oscillator concept for 12-oscillator quadruped leg-phase network |
| Sprowitz et al. — *Oncilla Robot* (Frontiers 2018) | AA-amp and ASL turning strategies |
| Bellegarda & Ijspeert 2022 — *IROS* | PMTG: RL modulating CPG oscillator setpoints directly |
| [Hiwonder ROSpug Wiki](https://wiki.hiwonder.com/projects/ROSPug/en/latest/) | Physical robot documentation |

### What We Took from Visual CPG-RL

| Paper Finding | Decision |
|---|---|
| Residual RL on CPG setpoints (PMTG) converges faster than raw joint control | 8-dim action space modulates `Δthigh_amp`, `Δhip_amp` |
| Exponential velocity reward `exp(-err²/σ)` gives smoother early-training gradients than L2 | `r_lin = exp(-‖err‖² / 0.25)` |
| LSTM policies are **catastrophically sensitive** to >80ms latency shift at sim-to-real boundary | Phase 3 only — MLP first until velocity tracking is reliable |
| MLP policy with robust sensor modelling is competitive on flat terrain | `MlpPolicy` (SB3) used in Phase 1 and 2 |
| CPG warm-start prevents degenerate standing solutions | Training starts from a working Trot CPG, not random joint commands |
