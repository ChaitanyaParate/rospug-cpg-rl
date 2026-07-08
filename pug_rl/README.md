# ROSpug RL — Technical Reference

> Detailed documentation for the MuJoCo simulation, CPG controller, IMU stabilisation, turning strategies, and RL pipeline design.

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
- [x] URDF exported from xacro and stripped of ROS-only elements (transmissions, Gazebo tags)
- [x] `pug_scene.xml` is the **single source of truth** for all physics parameters
- [x] **Actuators**: `kp=25.0`, position controllers, all 12 joints
- [x] **Torque limits**: `±2.9 N·m` on all joints (matches physical Hiwonder 30 kg·cm servo spec)
- [x] **Joint damping**: `0.8 N·m·s/rad` applied only to hinge joints via `<default>` — floating-base DOFs are correctly undamped
- [x] **Foot friction**: `friction="0.8 0.02 0.01"` on all 4 foot geoms (prevents MuJoCo's element-wise max from overriding with defaults)
- [x] **Timestep**: `0.001 s` (1000 Hz) — chosen to keep the actuator natural frequency (≈1468 rad/s for the calf at kp=25) safely below the Nyquist limit (3141 rad/s)
- [x] **IMU site**: `imu_site` with accelerometer and gyro sensors mounted on base_link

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

# Headless gait visualisation — IMU stabilisation active by default
python3 pug_rl/visualize_gaits.py --gait trot
python3 pug_rl/visualize_gaits.py --gait trot --turn-strategy aa   --turn-rate  1.0
python3 pug_rl/visualize_gaits.py --gait trot --turn-strategy asl  --turn-rate -1.0
python3 pug_rl/visualize_gaits.py --gait trot --turn-strategy tank --turn-rate  1.0

# Walk backward
python3 pug_rl/visualize_gaits.py --gait trot --reverse

# Override IMU gains (set to 0.0 to disable)
python3 pug_rl/visualize_gaits.py --gait trot --k-pitch 1.5 --k-roll -0.4

# TensorBoard (host: http://localhost:6006)
tensorboard --logdir pug_rl/logs --host 0.0.0.0 --port 6006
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

## Pre-Training Open Questions

These are concrete decisions that need to be made **before** training starts, derived from the roll-split experimental work above. They are cheap to resolve now and expensive to reconstruct once noisy gradients start accumulating.

---

### 1. Episode length vs. the 14-second settling transient

**Finding:** A fixed right-direction `Δhip_amp` split (the direction a policy could explore) produces ~42% elevated roll RMS for the first 14+ seconds of a trial before narrowing to ~11% above baseline. This is not a startup artifact — it persists across the 0–14s window with no external disturbance.

**Decision required:** Choose one:

- **Episodes ≥ 15s**: the policy sees past the transient and learns from steady-state behaviour. Slower per-update sample efficiency.
- **Episodes < 15s** (e.g. 5–10s, common in locomotion RL): accept that the policy will sample mostly from the elevated-roll regime when exploring right-direction hip splits. In this case, the reward **must** explicitly penalise roll magnitude or variance, or the policy has no gradient signal to distinguish "bad direction" from "direction not yet settled." The asymmetry between exploration directions will show up as noisy gradient variance, not a clean learning signal.

**Concrete check before training:** decide on episode length, then verify that the reward function produces a measurably different cumulative return for a right-split episode vs. a left-split episode of that length, using the fixed-split simulation from E-nodist as a testbed.

---

### 2. Termination threshold vs. the observable failure mode

**Finding:** `needs_reset()` in `visualize_gaits.py` triggers on `FALL_ROLL = 25°`. The maximum roll seen across all experiments was ~10.7° (right split, with disturbance). A right-split-heavy policy can sit in a ~5° RMS elevated regime indefinitely — bad, but not catastrophic by the existing threshold.

**Decision required:** Without a separate roll-penalty term in the reward, this failure mode is invisible to both the termination logic and the learning signal. PPO has no reason to avoid it; the agent never falls and never receives a large negative reward.

**Options:**
- Add a continuous roll penalty: `r_roll = -λ · roll²` per step, where `λ` is tuned so a 5° sustained roll produces a meaningful negative return over a 10s episode.
- Lower the termination threshold for *sustained* roll (e.g., reset if roll > 8° for > 1s), distinguishing gait oscillation from structural lean.
- Both.

**Do not leave this unresolved at training start.** Check: does your planned reward function produce a measurably different return for a right-split trajectory vs. baseline over a 10s episode? If not, add the penalty before training.

---

### 3. Post-training sanity check (lock in the number now)

**Baseline numbers to reuse:**

| Metric | Baseline | Left split | Right split |
|---|---|---|---|
| Full-trial RMS (20s, no disturbance) | 3.81° | 4.06° | 5.17° |
| Early-window RMS (0–14s) | ~3.7° | ~4.1° | ~5.4° (+42%) |
| Late-window RMS (15–19.5s) | 3.68° | 3.98° | 4.08° (+11%) |

**After training:** rerun the fixed-split test (E-nodist conditions) but replace the fixed `Δhip_amp=±0.15` with the trained policy's actual output when initialised with the same conditions. Compare the RMS profile to the above table.

- If the policy independently discovers to avoid or dampen the right-direction split, the roll reward signal was strong enough. Confirmed by early-window RMS closer to baseline than 5.4°.
- If the policy's right-split episodes still show 40%+ elevated early RMS, the roll reward was too weak to teach avoidance. Tune `λ` upward and retrain.

This gives a concrete before/after number instead of a vague "policy seems shaky" impression at the end of training.

---

## Key References

| Resource | Purpose |
|---|---|
| Su et al. 2024 — *Drones 8, 323* | Coupled Hopf oscillator concept adapted for 12-oscillator quadruped leg-phase network |
| Sprowitz et al. — *Oncilla Robot* (Frontiers 2018) | AA-amp and ASL turning strategies |
| Bellegarda & Ijspeert 2022 — *IROS* | PMTG: RL modulating CPG oscillator setpoints directly |
| [Hiwonder ROSpug Wiki](https://wiki.hiwonder.com/projects/ROSPug/en/latest/) | Physical robot documentation |
