# ROSPug RL

Reinforcement learning locomotion pipeline for the **Hiwonder ROSpug** 12-DOF quadruped robot.

Trains a residual PPO policy on top of a Hopf-oscillator CPG prior in MuJoCo, then transfers to hardware.  
The policy uses a **9-dim action space** that continuously blends Trot and Walk gaits via a learned mixing weight α.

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
docker compose run --rm -w /root/pug_ws rospug_train bash

# Inside the container — headless MuJoCo gait visualiser
cd ~/pug_ws
python3 pug_rl/visualize_gaits.py --gait trot

# Or with turning
python3 pug_rl/visualize_gaits.py --gait trot --turn-strategy tank --turn-rate 1.0

# Train a new run from scratch
python3 pug_rl/train_ppo.py --run-name my_run --timesteps 1000000

# Resume training from a checkpoint (recommended for Phase 5+)
python3 pug_rl/train_ppo.py \
    --resume pug_rl/runs/mixed_phase4_speed/best_model.zip \
    --timesteps 2000000 \
    --run-name mixed_phase5_cpg \
    --lr 5e-5

# Evaluate the best model (headless telemetry, straight forward)
python3 pug_rl/eval_policy.py \
    --run pug_rl/runs/mixed_phase4_speed \
    --episodes 3 --vx 0.3 --vy 0.0 --yaw 0.0

# Evaluate with live 3D MuJoCo viewer (requires X11 forwarding)
python3 pug_rl/eval_policy.py \
    --run pug_rl/runs/mixed_phase4_speed \
    --episodes 1 --vx 0.3 --vy 0.0 --yaw 0.0 --live

# Record a video of the first episode (requires imageio[ffmpeg] in image)
python3 pug_rl/eval_policy.py \
    --run pug_rl/runs/mixed_phase4_speed \
    --episodes 1 --vx 0.3 --vy 0.0 --yaw 0.0 --video

# Launch TensorBoard (accessible at http://localhost:6006)
tensorboard --logdir pug_rl/runs --host 0.0.0.0 --port 6006
```

**Command velocity limits** (Phase 4 trained range):

| Parameter | Min | Max |
|---|---|---|
| `--vx` (forward) | −0.1 m/s | **+0.6 m/s** |
| `--vy` (lateral) | −0.1 m/s | +0.1 m/s |
| `--yaw` (turn rate) | −0.4 rad/s | +0.4 rad/s |

> **Note:** `eval_policy.py` uses `--run <run_dir>` (the folder) and automatically loads
> `best_model.zip` and `vecnormalize.pkl` from that directory. Do **not** append `.zip` to the path.

Available `--gait` options: `trot`, `amble`, `walk`, `all`  
Available `--turn-strategy` options: `none`, `aa`, `asl`, `tank`  
`--turn-rate`: `-1.0` (right) → `0.0` (straight) → `+1.0` (left)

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
    │   └── pug_scene.xml            # MuJoCo scene — warehouse with obstacles
    ├── visualize_gaits.py           # Hopf CPG visualiser + closed-loop IMU stabilisation
    ├── pug_env.py                   # Gymnasium environment (PugEnv) — 9-dim action space
    ├── train_ppo.py                 # PPO training script (Stable-Baselines3)
    ├── eval_policy.py               # Headless / live / video policy evaluator
    ├── runs/
    │   ├── mixed_phase2_run1/           # Phase 2 baseline (eval reward ~3,702)
    │   ├── mixed_phase2_run1_continued/ # Phase 2 continued (eval reward ~3,909)
    │   ├── mixed_phase3_fast/           # Phase 3 — wider CMD_VX, higher W_FWD_VEL
    │   ├── mixed_phase4_speed/          # Phase 4 — best_model at step 1.54M (3,889 ± 321)
    │   │   ├── best_model.zip       ← CURRENT BEST MODEL
    │   │   └── vecnormalize.pkl
    │   └── mixed_phase5_cpg/            # Phase 5 — in progress (faster CPG)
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
| **Multi-gait blending (Option B) — parallel CPG + α mixing** | ✅ Done |
| **Hildebrand duty factor parameterisation (gait-indexed)** | ✅ Done |
| **9-dim action space (8× joint + 1× mixing weight α)** | ✅ Done |
| **Warehouse obstacle scene (`pug_scene.xml`)** | ✅ Done |
| Live 3D viewer + video recording from eval | ✅ Done |
| Phase 3 — faster CMD_VX range, W_FWD_VEL boost | ✅ Done |
| Phase 4 — reward kernel tuning (σ=0.15), VecNorm analysis | ✅ Done |
| **Phase 5 — faster CPG (Trot period 0.50s), resumed training** | 🔄 In Progress |
| LiDAR-based obstacle dodging | 🔲 Planned |
| Sim-to-real transfer | 🔲 Planned |

---

## Training History

| Run | Steps | Best Eval Reward | Key Changes |
|---|---|---|---|
| `mixed_phase2_run1` | 1M | ~3,702 | Baseline mixed-gait blending |
| `mixed_phase2_run1_continued` | +1M | ~3,909 | Resume, no changes |
| `mixed_phase3_fast` | +1M | ~3,895 | CMD_VX → (−0.1, +0.6), W_FWD_VEL → 2.5 |
| `mixed_phase4_speed` | +1M | **3,889 ± 321** | σ=0.08 caused collapse at 2.15M steps; σ reverted to 0.15 |
| `mixed_phase5_cpg` | +2M | — | Trot period 0.50s, lr=5e-5, `--no-norm` fresh stats |

> **Current best model:** `pug_rl/runs/mixed_phase4_speed/best_model.zip` (saved at step 1,540,000)

---

## Key Paper: Visual CPG-RL

> **"Visual CPG-RL: Learning Central Pattern Generators for Visually-Guided Legged Locomotion"**  
> Located at `papers/Visual CPG-RL: Learning Central Pattern Generators.pdf`

| Paper Finding | How We Applied It |
|---|---|
| **PMTG architecture**: RL policy modulates CPG setpoints rather than raw joint angles | 9-dim action space modulates `Δthigh_amp`, `Δhip_amp`, and mixing weight α on top of the Hopf CPG prior |
| **Residual action formulation**: policy outputs *deltas* on CPG parameters | `curr_thigh_amp = base_amp + action[i]`, clamped to safe range |
| **MLP policy on CPU is competitive with LSTM** for flat-terrain locomotion | `MlpPolicy` (SB3) on `device='cuda'` |
| **LSTM policies are catastrophically sensitive to latency distribution shift** (>80ms) | MLP-first until obstacle dodging is reliable; LSTM deferred |
| **CPG warm-start**: initialising from a working CPG prior prevents degenerate standing solutions | Training starts from a working Trot CPG |
| **Reward shaping**: exponential velocity tracking (`exp(-err²/σ)`) is smoother than L2 in early training | `r_lin = exp(-‖err‖² / 0.15)` — σ tuned per phase |

---

## Key References

| Resource | Purpose |
|---|---|
| Visual CPG-RL (in `papers/`) | PMTG architecture, LSTM latency findings, reward shaping |
| Su et al. 2024 — *Drones 8, 323* | Coupled Hopf oscillator concept adapted for 12-oscillator quadruped leg-phase network |
| Hildebrand 1965 — *J. Mammalogy* | Biomechanical duty factor ground truth for Trot (0.50) and Walk (0.75) |
| Sprowitz et al. — *Oncilla Robot* (Frontiers 2018) | AA-amp and ASL turning strategies |
| Bellegarda & Ijspeert 2022 — *IROS* | PMTG: RL modulating CPG oscillator setpoints directly |
| [Hiwonder ROSpug Wiki](https://wiki.hiwonder.com/projects/ROSPug/en/latest/) | Physical robot documentation |