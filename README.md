# ROSPug RL

Reinforcement learning locomotion pipeline for the **Hiwonder ROSpug** 12-DOF quadruped robot.

Trains a residual PPO policy on top of a Hopf-oscillator CPG prior in MuJoCo, then transfers to hardware.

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

# Train a PPO policy (Phase 2: forward velocity + strict posture)
python3 pug_rl/train_ppo.py --run-name trot_phase2 --timesteps 2000000

# Resume from a checkpoint with a lower learning rate
python3 pug_rl/train_ppo.py \
    --run-name trot_phase2_fwd_bonus \
    --resume pug_rl/runs/trot_phase1_XXX/best_model \
    --lr 1e-4 --timesteps 2000000

# Evaluate the best model (headless telemetry)
python3 pug_rl/eval_policy.py \
    --run pug_rl/runs/trot_phase2_fwd_bonus \
    --episodes 3 --vx 0.3 --vy 0.0 --yaw 0.0

# Evaluate with live 3D MuJoCo viewer (requires X11 forwarding)
python3 pug_rl/eval_policy.py \
    --run pug_rl/runs/trot_phase2_fwd_bonus \
    --episodes 3 --vx 0.3 --vy 0.0 --yaw 0.0 --live

# Record a video of the first episode
python3 pug_rl/eval_policy.py \
    --run pug_rl/runs/trot_phase2_fwd_bonus \
    --episodes 1 --vx 0.3 --vy 0.0 --yaw 0.0 --video

# Launch TensorBoard (accessible at http://localhost:6006)
tensorboard --logdir pug_rl/runs --host 0.0.0.0 --port 6006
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
├── papers/
│   └── Visual CPG-RL.pdf            # Key reference paper (see section below)
├── src/
│   └── pug_description/             # Official Hiwonder URDF, meshes, xacro
│       └── meshes/                  # 14× .STL files
└── pug_rl/                          # RL sub-project (see pug_rl/README.md)
    ├── models/
    │   └── pug_scene.xml            # MuJoCo scene — single source of truth for physics
    ├── visualize_gaits.py           # Hopf CPG visualiser + closed-loop IMU stabilisation
    ├── pug_env.py                   # Gymnasium environment (PugEnv)
    ├── train_ppo.py                 # PPO training script (Stable-Baselines3)
    ├── eval_policy.py               # Headless / live / video policy evaluator
    ├── runs/                        # Training logs, checkpoints, best_model.zip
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
| 60-ray LiDAR (12 sectors × 5 sub-rays, min-pooled) | ✅ Done |
| MuJoCo model symmetrisation (mass, inertia, joints) | ✅ Done |
| Gymnasium `pug_env.py` | ✅ Done |
| PPO residual policy training (Phase 1 — survival) | ✅ Done |
| PPO residual policy training (Phase 2 — velocity + posture) | ✅ Done |
| Live 3D viewer + video recording from eval | ✅ Done |
| Sim-to-real transfer | 🔲 Planned |

---

## Key Paper: Visual CPG-RL

> **"Visual CPG-RL: Learning Central Pattern Generators for Visually-Guided Legged Locomotion"**  
> Located at `papers/Visual CPG-RL: Learning Central Pattern Generators.pdf`

This paper directly informed the design of the ROSpug RL pipeline in the following ways:

| Paper Finding | How We Applied It |
|---|---|
| **PMTG architecture**: RL policy modulates CPG setpoints rather than raw joint angles, dramatically accelerating convergence | Our 8-dim action space modulates `Δthigh_amp` and `Δhip_amp` on top of the Hopf CPG prior, not raw joint positions |
| **Residual action formulation**: policy outputs *deltas* on CPG parameters, keeping the stable gait as the default behaviour | `curr_thigh_amp = base_amp + action[i]`, clamped to safe range |
| **MLP policy on CPU is competitive with LSTM** for flat-terrain locomotion when observation history is short | We use `MlpPolicy` (SB3) on `device='cuda'` but accept that CPU-side MuJoCo is the true bottleneck |
| **LSTM policies are catastrophically sensitive to latency distribution shift** (>80ms) | We deferred LSTM integration until the MLP policy reliably tracks velocity. LSTM will be phase 3 |
| **CPG warm-start**: initialising RL from a working CPG prior prevents the policy from collapsing to a degenerate standing solution | Our Phase 1 training starts from a working trot CPG, allowing PPO to fine-tune rather than learn locomotion from scratch |
| **Reward shaping**: exponential velocity tracking (`exp(-err²/σ)`) is smoother than L2 in early training | We use `exp(-lin_err / 0.25)` for velocity tracking reward |

---

## Key References

| Resource | Purpose |
|---|---|
| Visual CPG-RL (in `papers/`) | PMTG architecture, LSTM latency findings, reward shaping |
| Su et al. 2024 — *Drones 8, 323* | Coupled Hopf oscillator concept adapted for 12-oscillator quadruped leg-phase network |
| Sprowitz et al. — *Oncilla Robot* (Frontiers 2018) | AA-amp and ASL turning strategies |
| Bellegarda & Ijspeert 2022 — *IROS* | PMTG: RL modulating CPG oscillator setpoints directly |
| [Hiwonder ROSpug Wiki](https://wiki.hiwonder.com/projects/ROSPug/en/latest/) | Physical robot documentation |