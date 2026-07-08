# ROSPug RL

Reinforcement learning locomotion pipeline for the **Hiwonder ROSpug** 12-DOF quadruped robot.

Trains a residual policy on top of a Hopf-oscillator CPG prior in MuJoCo, then transfers to hardware.

---

## Architecture

Two separate Docker containers keep the RL training stack and the ROS deployment stack independent:

| Container | Image | Base | Purpose |
|---|---|---|---|
| `rospug_train` | `rospug-train:latest` | Ubuntu 24.04 + CUDA 12.6 | PPO training, MuJoCo simulation, TensorBoard |
| `rospug_deploy` | `rospug-deploy:latest` | Ubuntu 18.04 + ROS Melodic | ROS middleware, Gazebo, Jetson deployment |

---

## Quick Start — Training Container

```bash
# Build the training image (first time: ~15 min, downloads ~5 GB of CUDA layers)
docker compose build rospug_train

# Start an interactive session
docker compose run --rm rospug_train bash

# Inside the container — headless MuJoCo gait visualiser
cd ~/pug_ws
python3 pug_rl/visualize_gaits.py --gait trot

# Or with turning
python3 pug_rl/visualize_gaits.py --gait trot --turn-strategy tank --turn-rate 1.0

# Launch TensorBoard (accessible at http://localhost:6006)
tensorboard --logdir pug_rl/logs --host 0.0.0.0 --port 6006
```

Available `--gait` options: `trot`, `amble`, `walk`, `all`  
Available `--turn-strategy` options: `none`, `aa`, `asl`, `tank`  
`--turn-rate`: `-1.0` (right) → `0.0` (straight) → `+1.0` (left)

IMU stabilisation is active by default (`k_pitch=1.5`, `k_roll=-0.4`).  
Override with `--k-pitch <val>` and `--k-roll <val>`.

---

## Quick Start — Deployment / ROS Container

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
```

---

## Repository Structure

```
rospug_ws/
├── Dockerfile                       # Deployment image (ROS Melodic, Ubuntu 18.04)
├── Dockerfile.train                 # Training image  (CUDA 12.6, Ubuntu 24.04)
├── docker-compose.yml               # Both services: rospug_train + rospug_deploy
├── docker-entrypoint.sh             # Deployment entrypoint (sources ROS + workspace)
├── docker-entrypoint-train.sh       # Training entrypoint  (GPU check, no ROS)
├── src/
│   └── pug_description/             # Official Hiwonder URDF, meshes, xacro
│       └── meshes/                  # 14× .STL files
└── pug_rl/                          # RL sub-project (see pug_rl/README.md)
    ├── models/
    │   └── pug_scene.xml            # MuJoCo scene — single source of truth for physics
    ├── visualize_gaits.py           # Hopf CPG visualiser + closed-loop IMU stabilisation
    ├── pug_env.py                   # Gymnasium environment (in progress)
    ├── scripts/                     # Utility and diagnostic scripts
    └── README.md                    # Detailed technical documentation
```

---

## Hardware

| Component | Spec |
|---|---|
| Robot | Hiwonder ROSpug (12-DOF quadruped, 1.65 kg) |
| Servos | 12× Intelligent Serial Bus (30 kg·cm peak, 500–2500 pulse range) |
| Power | 11.1V high-voltage lithium battery (9.6V min – 12.6V max) |
| Onboard compute | Jetson Nano, Ubuntu 18.04, ROS Melodic |
| Perception | MS200 pulsed TOF Lidar (13.4m max range, 0.1m min, 7–15 Hz) |
| Dev machine | Acer Predator PT315-52, GTX 1650 Ti (4 GB VRAM), CUDA 12.6 |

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
| RL action space design + experimental validation | 🔲 In Progress |
| Training / deployment container split | ✅ Done |
| Gymnasium `pug_env.py` | 🔲 In Progress |
| PPO residual policy training | 🔲 Planned |
| Sim-to-real transfer | 🔲 Planned |