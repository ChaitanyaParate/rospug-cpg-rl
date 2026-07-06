# ROSPug RL

Reinforcement learning locomotion pipeline for the **Hiwonder ROSpug** 12-DOF quadruped robot.

Trains a residual policy on top of a Hopf-oscillator CPG prior in MuJoCo, then transfers to hardware.

---

## Quick Start

```bash
# On the host — allow Docker to use the X11 display
xhost +local:docker

# Launch the container
docker compose up -d
docker exec -it rospug_dev bash

# Inside the container
cd ~/pug_ws

# Visualise the default walking gait
rl-python pug_rl/visualize_gaits.py --gait walk

# Visualise with turning
rl-python pug_rl/visualize_gaits.py --gait trot --turn-strategy aa --turn-rate 1.0
rl-python pug_rl/visualize_gaits.py --gait trot --turn-strategy asl --turn-rate -0.5
rl-python pug_rl/visualize_gaits.py --gait trot --turn-strategy tank --turn-rate 1.0
```

Available `--gait` options: `trot`, `amble`, `walk`, `all`  
Available `--turn-strategy` options: `none`, `aa`, `asl`, `tank`  
`--turn-rate`: `-1.0` (right) → `0.0` (straight) → `+1.0` (left)

---

## Repository Structure

```
rospug_ws/
├── Dockerfile                       # Full reproducible image
├── docker-compose.yml               # GPU + X11 + volume mounts
├── docker-entrypoint.sh             # Auto-sources ROS + workspace
├── src/
│   └── pug_description/             # Official Hiwonder URDF, meshes, xacro
│       └── meshes/                  # 14× .STL files
└── pug_rl/                          # RL sub-project (see pug_rl/README.md)
    ├── models/
    │   └── pug_scene.xml            # MuJoCo scene — single source of truth for physics
    ├── visualize_gaits.py           # Hopf CPG visualiser (Trot / Amble / Walk + turning)
    ├── scripts/                     # Utility and diagnostic scripts
    ├── envs/
    │   └── pug_env.py               # ← Gymnasium environment (next milestone)
    └── README.md                    # Detailed technical documentation
```

---

## Hardware

| Component | Spec |
|---|---|
| Robot | Hiwonder ROSpug (12-DOF quadruped) |
| Onboard compute | Jetson Nano, Ubuntu 18.04, ROS Melodic |
| Perception | MS200 pulsed TOF Lidar (13.4m max range, 0.1m min, 7-15Hz) |
| Dev machine | Acer Predator PT315-52, GTX 1650 Ti |

---

## Project Status

| Milestone | Status |
|---|---|
| Docker + MuJoCo environment | ✅ Done |
| URDF → MuJoCo pipeline | ✅ Done |
| Physics sanity (kp, damping, torque limits) | ✅ Done |
| Hopf CPG open-loop gait (Trot / Amble / Walk) | ✅ Done |
| Turning manoeuvres (AA-amp, ASL, & Tank spin) | ✅ Done |
| Gymnasium `pug_env.py` | 🔲 Next |
| PPO residual policy training | 🔲 Planned |
| Sim-to-real transfer | 🔲 Planned |