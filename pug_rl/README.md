# ROSpug RL — Reinforcement Learning Locomotion

> Learning to walk from scratch using MuJoCo and PPO, then transferring to the Hiwonder ROSpug quadruped robot.

---

## Hardware

| Component | Spec |
|---|---|
| Robot | Hiwonder ROSpug (12-DOF quadruped) |
| Robot onboard | Jetson Nano, Ubuntu 18.04, ROS Melodic |
| Dev machine | Acer Predator PT315-52, GTX 1650 Ti |
| Training machine | RTX 3060 12GB VRAM |

---

## Current Status ✅

### Infrastructure
- [x] Custom Docker image: `rospug-rl:latest`
  - Base: `osrf/ros:melodic-desktop-full` (Ubuntu 18.04)
  - Python 3.8 venv at `/opt/rl_venv/` with MuJoCo, PyTorch CUDA 12.6, Stable-Baselines3, TensorBoard
  - Reproducible via `docker compose up --build -d`

### Model Pipeline
- [x] URDF exported from xacro: `pug_rl/models/pug_raw.urdf`
- [x] `fix_urdf_paths.py` — strips ROS-only elements that MuJoCo rejects:
  - 12× `<transmission>` (ros_control hardware interface)
  - 16× `<gazebo>` (Gazebo-specific physics params)
  - 37× `<material>` (color palette definitions)
  - Symlinks all 14 `.STL` mesh files next to the URDF
- [x] `pug_clean.urdf` loads successfully in MuJoCo

### Confirmed Model Properties
```
Bodies    : 13  (12 links + world)
Joints    : 12  (3 per leg × 4 legs, all revolute)
DOFs      : 12
Actuators : 0   ← to be added in scene MJCF
Geoms     : 14
```

### Joint Ordering (index → name)
```
[0] lf_joint   [1] lf_thigh   [2] lf_calf     ← left front
[3] lb_joint   [4] lb_thigh   [5] lb_calf     ← left back
[6] rf_joint   [7] rf_thigh   [8] rf_calf     ← right front
[9] rb_joint  [10] rb_thigh  [11] rb_calf     ← right back
```

### Viewer
- [x] MuJoCo interactive viewer opens (`MUJOCO_GL=osmesa`)
- Robot visible, physics running correctly (no floor/actuators yet)

---

## What Is Needed Next (Immediate)

### Step 1 — `pug_scene.xml` (MJCF scene file)
The URDF defines the robot body only. A MJCF scene wraps it to add:
- Ground plane (floor for the robot to stand on)
- 12 position actuators (kp=3.0) — required for the policy to control joints
- Robot spawned at standing height (~0.18m)
- Physics parameters: timestep=0.005s, joint damping

Without this, `Actuators: 0` means the RL policy has no way to command the robot.

### Step 2 — `pug_env.py` (Gymnasium Environment)
The core training environment. Defines:

| Component | Details |
|---|---|
| **Observation** (48-dim) | base RPY (3) + ang vel (3) + lin vel (3) + joint pos (12) + joint vel (12) + prev action (12) + cmd vel (3) |
| **Action** (12-dim) | Target joint positions in radians, scaled by 0.25 |
| **Reward** | Velocity tracking + alive bonus − torque − smoothness − foot slip |
| **Termination** | height < 5cm OR roll/pitch > 60° OR 1000 steps |
| **Reset** | Randomised standing pose + domain randomisation |

### Step 3 — `train.py` (PPO Training)
3-phase curriculum using Stable-Baselines3 PPO:

| Phase | Steps | Command velocity | Notes |
|---|---|---|---|
| Stand | 0–3M | 0 | Learn to stay upright |
| Walk | 3–15M | slow (0.3 m/s) | Learn basic locomotion |
| Trot | 15–50M | full (0.8 m/s) | Add domain randomisation |

Monitor with TensorBoard:
```bash
/opt/rl_venv/bin/tensorboard --logdir pug_rl/logs --host 0.0.0.0
# open: http://localhost:6006
```

---

## Future Aims (4-Month Roadmap)

### Month 1 — Foundations *(current)*
- [x] Docker environment
- [x] URDF → MuJoCo pipeline
- [x] Physics sanity check
- [ ] Read: Sutton & Barto Ch. 3 (MDP), PPO paper (Schulman 2017)
- [ ] `pug_scene.xml` with floor + actuators
- [ ] `pug_env.py` skeleton that runs without errors

### Month 2 — Environment
- [ ] Full observation/action/reward implementation
- [ ] Domain randomisation on reset (friction, mass, noise)
- [ ] `env.step()` verified with random actions (robot should survive >10 steps)
- [ ] Unit tests for reward components

### Month 3 — Training
- [ ] Phase 1 training (Stand): `ep_len_mean` > 500 steps
- [ ] Phase 2 training (Walk): robot moves forward consistently
- [ ] Phase 3 training (Trot): robot achieves target velocity
- [ ] TensorBoard logging: episode reward, episode length, entropy

### Month 4 — Sim-to-Real Transfer
- [ ] Gazebo validation (test policy in ROS simulation)
- [ ] Connect to physical robot via WiFi (AP mode: `HW*`, pw: `hiwonder`)
- [ ] Implement servo conversion layer:
  - Policy outputs: radians
  - Robot expects: servo units (0–1000, center=500)
  - Conversion: `servo = angle_rad × (1000/π) + 500` (with per-joint sign flips)
- [ ] Incremental hardware testing (action scale 0.1 → 1.0)
- [ ] Real vs sim joint trajectory comparison

---

## Repository Structure

```
rospug_ws/
├── Dockerfile                        # Full environment image
├── docker-compose.yml               # GPU + X11 + volume mounts
├── docker-entrypoint.sh             # Auto-sources ROS + workspace
├── src/
│   └── pug_description/             # Robot URDF, meshes, xacro files
│       └── meshes/                  # 14× .STL files
└── pug_rl/                          # RL project
    ├── models/
    │   ├── pug_raw.urdf             # Raw xacro output
    │   ├── pug_clean.urdf           # MuJoCo-compatible (ROS elements stripped)
    │   └── meshes/ → symlink        # Points to src/pug_description/meshes/
    ├── scripts/
    │   ├── fix_urdf_paths.py        # URDF cleaning pipeline
    │   └── test_mujoco_load.py      # Sanity check
    ├── envs/
    │   └── pug_env.py               # ← TODO: Gymnasium environment
    ├── deploy/
    │   ├── policy_runner_gazebo.py  # ← TODO: Test in Gazebo
    │   └── policy_runner_robot.py  # ← TODO: Deploy on real robot
    ├── train.py                     # ← TODO: PPO training script
    └── logs/                        # TensorBoard + saved policies
```

---

## Reproduce From Scratch

```bash
# 1. Clone
git clone <repo_url>
cd rospug_ws

# 2. Allow X11 for GUI
xhost +local:docker

# 3. Build and start
docker compose up --build -d
docker exec -it rospug_dev bash

# 4. Inside container — build ROS workspace
catkin_make -DCATKIN_BLACKLIST_PACKAGES="pug_peripherals"
source devel/setup.bash

# 5. Export URDF and prepare for MuJoCo
mkdir -p pug_rl/models
xacro src/pug_description/urdf/pug.urdf.xacro > pug_rl/models/pug_raw.urdf
/opt/rl_venv/bin/python pug_rl/scripts/fix_urdf_paths.py

# 6. Verify
/opt/rl_venv/bin/python pug_rl/scripts/test_mujoco_load.py
# Expected: ✅ MuJoCo load successful! — 12 joints, 12 DOFs

# 7. Visualise (optional)
export MUJOCO_GL=osmesa
/opt/rl_venv/bin/python -c "
import mujoco, mujoco.viewer, time
m = mujoco.MjModel.from_xml_path('pug_rl/models/pug_clean.urdf')
d = mujoco.MjData(m)
with mujoco.viewer.launch_passive(m, d) as v:
    while v.is_running():
        mujoco.mj_step(m, d); v.sync(); time.sleep(0.005)
"
```

---

## Key References

| Resource | Purpose |
|---|---|
| Sutton & Barto — *Reinforcement Learning* (free) | MDP theory, value functions |
| Schulman et al. 2017 — *PPO* (arXiv:1707.06347) | Training algorithm |
| Andrychowicz et al. 2020 — *Learning Dexterous In-Hand Manipulation* | Domain randomisation technique |
| [Hiwonder ROSpug Wiki](https://wiki.hiwonder.com/projects/ROSPug/en/latest/) | Physical robot documentation |
| `pug_node.py` lines 93–105 | Servo conversion constants for real robot deployment |
