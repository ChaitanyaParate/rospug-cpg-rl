# ROSPug RL

Reinforcement learning locomotion pipeline for the **Hiwonder ROSpug** 12-DOF quadruped robot.

Trains a residual PPO policy on top of a Hopf-oscillator CPG prior in MuJoCo, then transfers to hardware.  
The policy uses a **9-dim action space** that continuously blends Trot and Walk gaits via a learned mixing weight α.

---

## Architecture

![12-Oscillator Coupled Hopf CPG Network](pug_rl/12-Oscillator%20Coupled%20Hopf%20CPG%20Network.png)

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

# Resume training from a checkpoint (recommended)
python3 pug_rl/train_ppo.py \
    --resume pug_rl/runs/mixed_phase5_cpg_v2/best_model.zip \
    --timesteps 2000000 \
    --run-name mixed_phase6 \
    --lr 3e-5

# Evaluate the best model (headless telemetry, straight forward)
python3 pug_rl/eval_policy.py \
    --run pug_rl/runs/mixed_phase5_cpg_v2 \
    --episodes 3 --vx 0.3 --vy 0.0 --yaw 0.0

# Evaluate with live 3D MuJoCo viewer (requires X11 forwarding)
python3 pug_rl/eval_policy.py \
    --run pug_rl/runs/mixed_phase5_cpg_v2 \
    --episodes 1 --vx 0.3 --vy 0.0 --yaw 0.0 --live

# Record a video of the first episode (requires imageio[ffmpeg] in image)
python3 pug_rl/eval_policy.py \
    --run pug_rl/runs/mixed_phase5_cpg_v2 \
    --episodes 1 --vx 0.3 --vy 0.0 --yaw 0.0 --video

# Launch TensorBoard (accessible at http://localhost:6006)
tensorboard --logdir pug_rl/runs --host 0.0.0.0 --port 6006
```

**Command velocity limits** (Phase 5 v2 trained range):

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
│   ├── Visual CPG-RL.pdf            # PMTG architecture reference
│   ├── SYNLOCO.pdf                  # CPG + RL hybrid locomotion baseline
│   └── SYNLOCO-VE_*.pdf             # Neural velocity estimator architecture (Section 4.2)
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
    ├── collect_ve_data.py           # SYNLOCO-VE: collects 50-step proprioception history dataset
    ├── train_ve.py                  # SYNLOCO-VE: trains MLP velocity estimator (512→256→128, ELU)
    ├── ve_dataset/
    │   ├── X_train.npy              # (500000, 2100) — 50 steps × 42 proprioceptive dims
    │   ├── Y_train.npy              # (500000, 3)    — ground-truth [vx, vy, vz]
    │   └── collect_log.txt          # Data collection run log
    ├── runs/
    │   ├── mixed_phase2_run1/           # Phase 2 baseline (eval reward ~3,702)
    │   ├── mixed_phase2_run1_continued/ # Phase 2 continued (eval reward ~3,909)
    │   ├── mixed_phase3_fast/           # Phase 3 — wider CMD_VX, higher W_FWD_VEL
    │   ├── mixed_phase4_speed/          # Phase 4 — best_model at step 1.54M (3,889 ± 321)
    │   ├── mixed_phase5_cpg/            # Phase 5 attempt 1 — failed (--no-norm bug)
    │   ├── mixed_phase5_cpg_v2/        # Phase 5 v2 — CURRENT BEST PPO (4,059 ± 95 @ step 2.48M)
    │   │   ├── best_model.zip       ← CURRENT BEST PPO MODEL
    │   │   └── vecnormalize.pkl
    │   └── ve_estimator/            # SYNLOCO-VE velocity estimator
    │       ├── ve_best.pt           ← BEST VE CHECKPOINT (epoch 197, val_loss=0.001048)
    │       ├── ve_best_scripted.pt  ← TorchScript export (for ROS deployment)
    │       └── train_log.txt        # Training log (200 epochs)
    └── README.md                    # Detailed technical documentation
```

---

## Hardware

| Component | Spec |
|---|---|
| Robot | Hiwonder ROSpug (12-DOF quadruped, 1.65 kg) |
| Servos | 12× HTS-30HS Serial Bus — **30 kg·cm / 2.94 N·m stall @ 12V**, 10.47 rad/s no-load, 0–240° / 1000 units |
| Power | 11.1V 3S LiPo (9.6V min – 12.6V max); measured sag ~50–170 mV under 12-servo hold |
| Onboard compute | Jetson Nano, Ubuntu 18.04, ROS Melodic |
| Perception | MS200 pulsed TOF Lidar (13.4m max range, 0.1m min, 7–15 Hz) |
| Dev machine | Acer Predator PT315-52, GTX 1650 Ti (4 GB VRAM), CUDA 12.6 |

---

## Hardware Characterisation — Key Measured Parameters

> Full dataset: `src/pug_bringup/scripts/hw_characterisation.json`  
> Full reference: `pug_rl/HW_CHARACTERISATION_README.md`  
> All measurements are **unloaded (robot suspended)**. Loaded re-runs are the highest-priority remaining task.

### Communications & Timing

| Metric | Value | RL Impact |
|--------|-------|-----------|
| Mean RTT | **21.0 ms** | True observation delay |
| RTT p5–p95 | **17–31 ms** | Use as `DR_LATENCY_RANGE` (current code has wrong `50–90 ms` — fix before next run) |
| Effective observation rate | **46.9 Hz** | Cannot poll servos faster than this |
| Command write rate (100 Hz, 12 servos) | ✅ **100.0 Hz** achieved | Policy can command at 100 Hz |
| Max RTT spike | 111.4 ms | Include in latency buffer; not a typical value |

### Actuator Dynamics (Unloaded)

| Metric | Hip | Thigh | Calf |
|--------|-----|-------|------|
| **-3 dB bandwidth (Bode)** | **5.5 Hz** | **5.5 Hz** | **5.5 Hz** |
| Step rise time (large signal) | 120.3 ms | 78.4 ms | 100.7 ms |
| Step settling time (2%) | 237.3 ms | 231.9 ms | 221.6 ms |
| Backlash | 0.00021 rad | 0.00021 rad | **0.00168 rad** |

> CPG commands above **1.5 Hz** accumulate >40° phase lag on the thigh. Calf has 8× more backlash than hip/thigh due to the four-bar linkage.

### IMU (Static, Flat Surface, n=250)

| Axis | Gyro Bias (rad/s) | Gyro Noise σ | Accel Bias (m/s²) | Accel Noise σ |
|------|-------------------|--------------|--------------------|---------------|
| X (forward) | +0.01169 | 0.00229 | +0.046 | **0.238** |
| Y (lateral / roll axis) | -0.00525 | **0.01423** | **+0.589** | 0.033 |
| Z (vertical) | -0.00133 | 0.00261 | +0.052 (≈ g) | 0.162 |

> ⚠️ Y-axis accel bias (+0.589 m/s²) and gyro noise (6× X/Z) are anomalously high — investigate before EKF integration.  
> ⚠️ ROS driver hardcodes covariance at 0.0004; measured X-axis variance is **141× larger** (0.0566).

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
| **Dynamic duty factor parameterisation (speed-scaled, Robilliard 2007)** | ✅ Done |
| **9-dim action space (8× joint + 1× mixing weight α)** | ✅ Done |
| **Warehouse obstacle scene (`pug_scene.xml`)** | ✅ Done |
| Live 3D viewer + video recording from eval | ✅ Done |
| Phase 3 — faster CMD_VX range, W_FWD_VEL boost | ✅ Done |
| Phase 4 — reward kernel tuning (σ=0.15), VecNorm analysis | ✅ Done |
| **Phase 5 v1** — `--no-norm` bug caused collapse (aborted) | ✅ Done |
| **Phase 5 v2 — faster CPG (Trot 2 Hz), correct VecNorm resume** | ✅ Done |
| **SYNLOCO-VE — data collection (500k steps, 34 min)** | ✅ Done |
| **SYNLOCO-VE — velocity estimator MLP training (200 epochs)** | ✅ Done |
| **SYNLOCO-VE — VE accuracy: MAE vx=1.29 cm/s, vy=1.17, vz=1.19** | ✅ Done |
| **Hardware characterisation suite (17 tests, multi-joint Bode/Step/Backlash/IMU)** | ✅ Done |
| **`hw_characterisation.json` — ground truth dataset for DR calibration** | ✅ Done |
| SYNLOCO-VE — integrate VE into ROS deployment node | 🔲 Next |
| Loaded actuator dynamics (Tests 6, 7 on ground) | 🔲 Next |
| Fix `DR_LATENCY_RANGE` code contradiction (line 142 vs 643 in `pug_env.py`) | 🔲 Next |
| Sim-to-real transfer | 🔲 In Progress |

---

## Training History

| Run | Cumul. Steps | Best Eval Reward | Avg Speed | Key Changes |
|---|---|---|---|---|
| `mixed_phase2_run1` | 1M | ~3,702 | ~0.06 m/s | Baseline mixed-gait blending |
| `mixed_phase2_run1_continued` | 2M | ~3,909 | ~0.08 m/s | Resume, no changes |
| `mixed_phase3_fast` | 3M | ~3,895 | ~0.08 m/s | CMD_VX → (−0.1, +0.6), W_FWD_VEL → 2.5 |
| `mixed_phase4_speed` | 4M | 3,889 ± 321 | ~0.10 m/s | σ=0.08→collapse at 2.15M; reverted to 0.15 |
| `mixed_phase5_cpg` | ~4.5M | — | — | Aborted — `--no-norm` stripped VecNormalize |
| `mixed_phase5_cpg_v2` | 6M | **4,059 ± 95** | **~0.12 m/s** | Trot 2 Hz, correct VecNorm resume, lr=5e-5 |
| `ve_estimator` (SYNLOCO-VE) | — | val_loss=0.001048 | MAE vx=1.3 cm/s | 500k-step dataset, 200-epoch MLP training |

> **Current best model:** `pug_rl/runs/mixed_phase5_cpg_v2/best_model.zip` (step 2,480,000)
> Best eval: **4,059.2 ± 94.5** — new all-time project high 🏆
> Displacement: `1.83m` over 15s (avg **0.122 m/s**), lateral drift only −0.14m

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
| **SYNLOCO** (in `papers/`) | CPG + RL hybrid locomotion framework; basis for SYNLOCO-VE |
| **SYNLOCO-VE** (in `papers/`) | Neural velocity estimator architecture (3-layer MLP, ELU, Section 4.2) |
| Su et al. 2024 — *Drones 8, 323* | Coupled Hopf oscillator concept adapted for 12-oscillator quadruped leg-phase network |
| **Gait characterisation and classification in horses** (`papers/`) | Biomechanical ground truth: duty factor decays dynamically with speed |
| Sprowitz et al. — *Oncilla Robot* (Frontiers 2018) | AA-amp and ASL turning strategies |
| Bellegarda & Ijspeert 2022 — *IROS* | PMTG: RL modulating CPG oscillator setpoints directly |
| [Hiwonder ROSpug Wiki](https://wiki.hiwonder.com/projects/ROSPug/en/latest/) | Physical robot documentation |