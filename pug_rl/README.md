# ROSpug RL — Technical Reference

> Detailed documentation for the MuJoCo simulation, CPG controller, turning strategies, and RL pipeline design.

---

## Hardware

| Component | Spec |
|---|---|
| Robot | Hiwonder ROSpug (12-DOF quadruped) |
| Robot onboard | Jetson Nano, Ubuntu 18.04, ROS Melodic |
| Dev machine | Acer Predator PT315-52, GTX 1650 Ti |
| Servos | Hiwonder 30 kg·cm (≈ 2.94 N·m) |

---

## Current Status ✅

### Infrastructure
- [x] Custom Docker image: `rospug-rl:latest`
  - Base: `osrf/ros:melodic-desktop-full` (Ubuntu 18.04)
  - Python 3.8 venv at `/opt/rl_venv/` with MuJoCo, PyTorch CUDA 12.6, Stable-Baselines3, TensorBoard
  - Reproducible via `docker compose up --build -d`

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
| Calf leads thigh by `π/2` | Verified by fitting `a·cos(ωt)+b·sin(ωt)` to state trajectories; calf peak occurs 1/4 cycle before thigh peak, ensuring the thigh swings purely forward during swing phase and purely backward during stance phase |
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

### Usage

```bash
rl-python pug_rl/visualize_gaits.py --gait trot --turn-strategy aa   --turn-rate  1.0   # left
rl-python pug_rl/visualize_gaits.py --gait trot --turn-strategy asl  --turn-rate -1.0   # right
rl-python pug_rl/visualize_gaits.py --gait trot --turn-strategy tank --turn-rate  1.0   # spin in place left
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

# 2. Allow X11 for GUI
xhost +local:docker

# 3. Build and start
docker compose up --build -d
docker exec -it rospug_dev bash

# 4. Inside container — build ROS workspace
catkin_make -DCATKIN_BLACKLIST_PACKAGES="pug_peripherals"
source devel/setup.bash

# 5. Visualise
rl-python pug_rl/visualize_gaits.py --gait trot
```

---

## Next Steps

### Step 2 — `pug_env.py` (Gymnasium Environment)

| Component | Details |
|---|---|
| **Observation** (60-dim) | base RPY (3) + ang vel (3) + lin vel (3) + joint pos (12) + joint vel (12) + prev action (12) + cmd vel (3) + **lidar (12)** |
| **Action** (12-dim) | Residual joint position offsets added on top of CPG output, scaled by 0.25 |
| **Reward** | Velocity tracking + alive bonus − torque penalty − smoothness − foot slip |
| **Termination** | height < 5 cm OR pitch > 25° OR roll > 20° OR 1000 steps |
| **Reset** | Randomised standing pose + domain randomisation (friction, mass, kp noise) |

> **Note on LiDAR Processing:** The robot is equipped with the MS200 pulsed TOF Lidar. The 12-ray simulated LiDAR is mounted flat (horizontal) to perfectly match the real hardware. During walking, pitching of the robot will cause rays to hit the floor. The environment does *not* artificially tilt the rays. Instead, the raw LiDAR data (clipped to the MS200's physical bounds: min 0.1m, max 13.4m) is passed to the neural network alongside the **IMU orientation (Roll and Pitch)**. The RL agent naturally learns sensor fusion—correlating the IMU pitch with the LiDAR returns to distinguish between walls and the floor, exactly as a real autonomous system must.

### Step 3 — PPO Residual Training

| Phase | Steps | Command velocity | Notes |
|---|---|---|---|
| Stand | 0–3M | 0 | Learn to stay upright |
| Walk | 3–15M | 0.3 m/s | Learn basic CPG-guided locomotion |
| Trot | 15–50M | 0.8 m/s | Add domain randomisation |

### Step 4 — Sim-to-Real Transfer

- Validate policy in Gazebo
- Connect to physical robot via WiFi (`HW*`, pw: `hiwonder`)
- Servo conversion: `servo_unit = angle_rad × (1000/π) + 500` (with per-joint sign flips from `pug_node.py:93–105`)

---

## Key References

| Resource | Purpose |
|---|---|
| Su et al. 2024 — *Drones 8, 323* | Coupled Hopf oscillator concept adapted for 12-oscillator quadruped leg-phase network |
| Sprowitz et al. — *Oncilla Robot* (Frontiers 2018) | AA-amp and ASL turning strategies (§4.4) |
| Schulman et al. 2017 — *PPO* (arXiv:1707.06347) | Training algorithm |
| Andrychowicz et al. 2020 — *Learning Dexterous Manipulation* | Domain randomisation technique |
| Sutton & Barto — *Reinforcement Learning* | MDP theory, value functions |
| [Hiwonder ROSpug Wiki](https://wiki.hiwonder.com/projects/ROSPug/en/latest/) | Physical robot documentation |
