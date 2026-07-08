# ROSpug RL — Technical Reference

> Detailed documentation for the MuJoCo simulation, CPG controller, turning strategies, and RL pipeline design.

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

# Headless gait visualisation (OSMesa, no X11 needed)
python3 pug_rl/visualize_gaits.py --gait trot
python3 pug_rl/visualize_gaits.py --gait trot --turn-strategy aa   --turn-rate  1.0
python3 pug_rl/visualize_gaits.py --gait trot --turn-strategy asl  --turn-rate -1.0
python3 pug_rl/visualize_gaits.py --gait trot --turn-strategy tank --turn-rate  1.0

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

## Key References

| Resource | Purpose |
|---|---|
| Su et al. 2024 — *Drones 8, 323* | Coupled Hopf oscillator concept adapted for 12-oscillator quadruped leg-phase network |
| Sprowitz et al. — *Oncilla Robot* (Frontiers 2018) | AA-amp and ASL turning strategies |
| [Hiwonder ROSpug Wiki](https://wiki.hiwonder.com/projects/ROSPug/en/latest/) | Physical robot documentation |
