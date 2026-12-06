# ROSpug CPG-RL — Sim-to-Real Hierarchical RL Control, Dynamic Obstacle Avoidance & Hardware Characterization

**Sim-to-real hierarchical reinforcement learning** deployment, empirical actuator/observer characterization, real-time LiDAR dynamic obstacle avoidance, and experimental Wi-Fi offloaded 2D SLAM for the **Hiwonder ROSpug** 12-DOF serial-bus quadruped:

- **Low-Level Control (`20 Hz`):** A sim-to-real **CPG-RL / PMTG** policy converts body velocity targets into real-time **12-DOF joint position commands** (`obs[1, 60] -> actions[1, 16]`) over half-duplex serial-bus servos.
- **High-Level Control (`4 Hz` + `10 Hz` reflexes):** A sim-to-real LiDAR navigation policy performs **dynamic obstacle detection and avoidance** from live 2D scans, streaming safe velocity commands `(vx, vy, wz)` to the low-level controller.

The ROS Melodic catkin workspace in [`src/`](src/README.md) builds on **[Hiwonder/ROSpug](https://github.com/Hiwonder/ROSpug)** with custom CPG-RL runtime nodes, calibration tools, autonomous navigation, and a ROS 2 Jazzy SLAM offload bridge, paired with the companion Isaac Lab training repository [`ChaitanyaParate/rospug_isaac_lab`](https://github.com/ChaitanyaParate/rospug_isaac_lab) and simulation deployment repository [`ChaitanyaParate/rospug-isaac-sim-deployment`](https://github.com/ChaitanyaParate/rospug-isaac-sim-deployment) (where 2D SLAM mapping and autonomous navigation work reliably alongside low-level joint control and high-level dynamic obstacle avoidance).

---

## Hardware Demo

### Static Obstacle Avoidance (Physical Robot — Side-by-Side)
<!-- For an inline GitHub video player, drag media/rospug_static_obstacle_sbs.mp4 into the GitHub web editor and paste its https://github.com/user-attachments/assets/... URL here -->
[▶ Watch Static Obstacle Avoidance Hardware Demo (`1:31`, MP4)](media/rospug_static_obstacle_sbs.mp4)

### Dynamic Obstacle Avoidance (Physical Robot — Side-by-Side)
<!-- For an inline GitHub video player, drag media/rospug_dynamic_obstacle_sbs.mp4 into the GitHub web editor and paste its https://github.com/user-attachments/assets/... URL here -->
[▶ Watch Dynamic Obstacle Avoidance Hardware Demo (`1:31`, MP4)](media/rospug_dynamic_obstacle_sbs.mp4)

---

## Highlights

- **Sim-to-Real Transfer & Empirical Actuator/Observer Characterization:** Transfers policies trained in NVIDIA Isaac Lab (`ActuatorNetMLP`, RTX LiDAR) to the physical 12-DOF quadruped; identifies half-duplex serial-bus latency across **480 whole-body Step-0 trials** ($`t_{50\%}(D) = 58.95 + 0.350 D\text{ ms}`$), validates a **calibrated 2nd-order software observer** (**50.6%–62.1%** shared-observer held-out MAE reduction across 5 profiles/calf; **51.0%–67.1%** per-calf), quantifies **+36.8 ms standing-load lag shift**, and audits a **36-trial factorial + 8-trial ABBA** runway benchmark (**0 falls**).
- **Low-Level Control — 20 Hz 12-DOF Joint Command Generation (Stage 1 CPG-RL):** Deploys an asymmetric rear-swing **16-dim PMTG** MLP policy (`policy.onnx`, `obs[1, 60] -> actions[1, 16]`, `~0.34 ms` ORT inference, `6.17–6.30 ms` loop time) over a coupled 12-oscillator Hopf CPG prior to compute real-time **12-DOF joint targets and serial-bus PWM commands** via four-bar calf kinematics, `+90° CCW` IMU axis alignment, post-clamp software observer feedback, and closed-loop yaw stabilization (**`+1.36°` end yaw drift over 30 s, 0 recoveries** in `v192/trial108`).
- **High-Level Control — 4 Hz Dynamic Obstacle Detection & Avoidance (Stage 2B):** Runs an on-board high-level ONNX navigation policy (`highlevel_nav_policy.onnx`, 48-dim obs over `[-100°, +100°]` `3.5 m` Oradar MS200 LiDAR scans) paired with `10 Hz` `< 0.22 m` emergency safety reflexes (`mode:=neural` or `mode:=classical`) to detect static and dynamic obstacles and feed collision-free `(vx, vy, wz)` velocity commands to the low-level joint controller.
- **Wi-Fi Offloaded 2D SLAM & Navigation (Experimental — [`laptop_nav/`](laptop_nav/README.md)):** Streams binary UDP (`PIMU`/`PSCN` $\to$ `:55001`, `PCMD` $\leftarrow$ `:55002`) from the Jetson (`12.0 m` LiDAR filter) to a ROS 2 Jazzy laptop running the same `slam_toolbox`, `nav2_amcl`, and global A* stack validated in [`ChaitanyaParate/rospug-isaac-sim-deployment`](https://github.com/ChaitanyaParate/rospug-isaac-sim-deployment), plus deadman teleop (`teleop_hold.py`) and on-board Stage 2B obstacle avoidance on disconnect. **Sim vs. Real Status:** While 2D SLAM mapping and autonomous navigation work accurately in Isaac Sim deployment, physical hardware occupancy-grid maps currently have **coarse geometric fidelity** due to open-loop dead-reckoning odometry drift (no leg/contact encoders), gait-induced pitch/roll tilt of the 2D LiDAR scan plane, and sparse `10 Hz` MS200 scan-matching constraints.

---

## System Architecture

![ROSpug System Architecture](docs/assets/system_architecture.png)

| Layer | Location | Platform | Role |
|---|---|---|---|
| **Sim-to-Real Training** | [`ChaitanyaParate/rospug_isaac_lab`](https://github.com/ChaitanyaParate/rospug_isaac_lab) | Ubuntu 24.04, Isaac Lab | Massively-parallel PPO training (`ActuatorNetMLP` / RTX LiDAR) |
| **Simulation Deployment** | [`ChaitanyaParate/rospug-isaac-sim-deployment`](https://github.com/ChaitanyaParate/rospug-isaac-sim-deployment) | Ubuntu 24.04, Isaac Sim + ROS 2 Jazzy | Full `20 Hz` low-level & `4 Hz` high-level RL control + working 2D SLAM mapping & autonomous navigation |
| **On-Robot Runtime** | [`src/`](src/README.md) | Ubuntu 18.04, ROS Melodic | `20 Hz` low-level CPG-RL joint control, `4 Hz` high-level dynamic obstacle avoidance, UDP bridge |
| **Laptop SLAM/Nav Offload** | [`laptop_nav/`](laptop_nav/README.md) | Ubuntu 24.04, ROS 2 Jazzy | Experimental hardware 2D SLAM (coarse occupancy-grid mapping), `AMCL`, A* planning, deadman teleop |

**Hardware Platform:** Hiwonder ROSpug (`1.65 kg`, 12× HTS-30HS `2.94 N·m` serial bus servos over half-duplex UART, `11.1 V` 3S LiPo, Jetson Nano, Oradar MS200 ToF LiDAR, four-bar calf linkages with `3–5°` output play vs. `5.5 Hz` unloaded servo bandwidth).

---

## Key Empirical Results (For Paper Reviewers)

All raw datasets, statistical scripts, and telemetry audits live inside this repository for full reproducibility ([`scripts/README.md`](scripts/README.md), [`docs/HARDWARE_BENCHMARKS.md`](docs/HARDWARE_BENCHMARKS.md)).

| Study | Scope & Sample | Verified Result | Source |
|---|---|---|---|
| **Verified Stage 1 Baseline (`v192`)** | `30.0 s` (`600` steps @ `20 Hz`, `yaw_trim=-0.07`, heading+rate hold) | End yaw **`+1.36°`** (`+1.66° ± 1.68°`), Roll `-0.22° ± 2.75°`, `0` recoveries, `0%` saturation | [`v192 README`](hardware_run_log/v192_verified_30s_yaw_trim_0.07/README.md) |
| **Step-0 Timing Sweep** | `480` step trials across all 12 servos ($D \in \lbrace 10,25,50,100 \rbrace$ ms) | $`t_{50\%}(D) = 58.95 + 0.350 D\text{ ms}`$ ($R^2 = 0.454$); $t_\text{onset} \approx 39\text{–}47\text{ ms}$ | [`data/step0_duration_sweep_all12/`](data/step0_duration_sweep_all12/README.md) |
| **H2 Calibrated Observer ($O_\text{cal}$)** | 5-fold CV + held-out eval (`n=5` profiles/calf, $\omega_n=22.492, \zeta=0.889$) | **50.6%–62.1% MAE reduction** (per-calf **51.0%–67.1%**); `50 ms` shift explains `48.1%–61.4%` | [`scripts/results/h2/README.md`](scripts/results/h2/README.md) |
| **36-Trial Factorial Benchmark** | `3` arms × `4` seeds × `3` repeats (`400` steps/trial) | **0 falls**; Arm 4 action rate `-29.3%` (`0.487` vs. `0.689`, paired $p=0.083$); $N=4$ seed diffs $p>0.05$ | [`data/from_robot_raw/`](data/from_robot_raw/) |
| **Standing-Load & 8-Trial ABBA** | Matched-voltage load (`n=40` Step-0, `16` wave pairs) + unclipped post-clamp ABBA | Standing increases $`t_{50\%}`$ by **`+27.65 ms`** ($p=0.015$) & 40 Hz lag by **`+36.81 ms`**; ABBA $p \ge 0.44$ | [`data/mitigation_suite/`](data/mitigation_suite/matched_voltage_summary.json) |

> **Methodological Scope Note:** In the factorial arm design (`Arm 1`: nominal $\mathcal{U}[16.5, 40]\text{ ms}$ delay + nominal 1st-order observer; `Arm 2`: nominal delay + shared 2nd-order observer, omitted; `Arm 3`: fixed `50 ms` delay + nominal 1st-order observer; `Arm 4`: fixed `50 ms` delay + shared 2nd-order observer; `Arm 5`: broad $\mathcal{U}[20, 80]\text{ ms}$ DR + nominal observer, sim-only), the 36-trial hardware campaign evaluated Arms 1, 3, and 4 under fixed arm order (`Arm 1 -> Arm 3 -> Arm 4`) and legacy rear clamps (`83.6%–85.8%` pinning), both explicitly audited and addressed in the ABBA suite. Between-seed heading-drift variance exceeds within-checkpoint repeatability (`1.4×–3.0×`). Full proofs, Tables V–VI, ANOVA reconciliation (`< 10^-15`), and methodological details are documented in [`docs/HARDWARE_BENCHMARKS.md`](docs/HARDWARE_BENCHMARKS.md).

---

## Quick Start

### 1. Stage 1 Locomotion on Jetson Nano
```bash
# Stop background auto-start service holding /dev/rrc
sudo systemctl stop pug_bringup.service && sudo killall -9 rosmaster roslaunch python python3

# Launch 20 Hz CPG-RL locomotion (v192 verified defaults)
roslaunch pug_bringup pug_rl_hw.launch
```

### 2. On-Board Stage 2B Autonomous Navigation
```bash
roslaunch pug_bringup pug_highlevel_nav.launch mode:=neural      # 4 Hz ONNX + 10 Hz safety reflexes
roslaunch pug_bringup pug_highlevel_nav.launch mode:=classical   # 5-zone reactive + IMU heading PID
```

### 3. Wi-Fi Offloaded 2D SLAM & Navigation (Experimental — Jetson + Laptop)
```bash
# Push offload scripts & 12 m filter to Jetson, then launch robot side:
bash scripts/deploy/sync_to_robot.sh
# On Jetson Nano:
roslaunch pug_bringup pug_hw_wifi_offload.launch laptop_ip:=<LAPTOP_IP>

# On Laptop (ROS 2 Jazzy) — Terminal 1 (SLAM + RViz2) & Terminal 2 (hold-to-move deadman teleop):
bash ~/rospug-cpg-rl/laptop_nav/run_hw_offload.sh
bash ~/rospug-cpg-rl/laptop_nav/run_teleop.sh

# Save map, then run AMCL + Global A* navigation (mode:=classical or mode:=neural):
ros2 run nav2_map_server map_saver_cli -f ~/rospug-cpg-rl/laptop_nav/maps/room_map
bash ~/rospug-cpg-rl/laptop_nav/run_hw_offload.sh \
    enable_slam:=false enable_localization:=true \
    map:=~/rospug-cpg-rl/laptop_nav/maps/room_map.yaml mode:=classical
```
> **Note:** Online 2D occupancy-grid mapping is functional end-to-end, but map geometric fidelity is currently **coarse** due to dead-reckoning odometry drift, 2D LiDAR plane tilt during walking gaits, and sparse MS200 scan-matching constraints. See [`laptop_nav/README.md`](laptop_nav/README.md) for wire protocol, noise filters, and safety overrides.

### 4. Reproduce Paper Audits & Figures (Offline)
```bash
python3 scripts/paper/audit_paper_telemetry.py
python3 scripts/paper/generate_paper_figures.py
python3 scripts/benchmarks/h2_evaluate_held_out.py
```

---

## Repository Structure & Documentation Index

```text
rospug-cpg-rl/
├── README.md                              # Project overview, empirical summary & quick start
├── MATHEMATICS.md                         # Formal equations: Hopf CPG, PMTG, 4-bar cubics & observers
├── COMMANDS.md                            # Operational command cheatsheet
│
├── src/                                   # ROS Melodic catkin workspace (based on Hiwonder/ROSpug)
│   ├── pug_bringup/
│   │   ├── config/                        # laser_filter_slam.yaml (12.0 m MS200 SLAM filter)
│   │   ├── launch/                        # pug_rl_hw.launch, pug_highlevel_nav.launch, pug_hw_wifi_offload.launch
│   │   └── scripts/                       # pug_rl_node.py, pug_highlevel_controller.py, pug_wifi_bridge_robot.py,
│   │                                      # visualize_gaits.py, exported/, exported_high_level_control/
│   └── pug_description/, pug_driver/, pug_peripherals/, ...
│
├── laptop_nav/                            # Self-contained ROS 2 Jazzy Wi-Fi SLAM & navigation offload
│   ├── wifi_bridge_laptop.py              # Binary UDP <-> ROS 2 bridge, scan unwrap, speckle filter & ZUPT odom
│   ├── teleop_hold.py                     # Hold-to-move deadman keyboard teleop (Tk GUI + terminal fallback)
│   ├── launch/hw_offload.launch.py        # Bridge + laser_filters + slam_toolbox/AMCL + A* nav + RViz2
│   ├── config/                            # slam_toolbox_hw.yaml, amcl_hw.yaml, rospug_hw_params.yaml
│   ├── run_hw_offload.sh, run_teleop.sh   # One-command ROS 2 Jazzy launchers
│   └── maps/                              # Saved room occupancy maps (.yaml / .pgm)
│
├── scripts/                               # Automated characterization, benchmark, audit & deploy tools
│   ├── benchmarks/                        # H1–H3 validation, direct SDK timing, optical validation & statistical tests
│   ├── mitigation/                        # Matched-voltage load suite, 3-cycle backlash & ABBA runway runner/analyzer
│   ├── calibration/                       # Bench servo sweeps, 4-bar LUT fitting & characterisation scripts
│   ├── paper/                             # audit_paper_telemetry.py, generate_paper_figures.py & data organizers
│   ├── isaac_phase2/                      # Companion Isaac Lab multi-seed Phase 2 training & replay scripts
│   ├── deploy/                            # sync_to_robot.sh & deploy_and_run_trial.sh
│   ├── h1_benchmark/, h1_sim_benchmarks/  # Matched 44-run hardware & Isaac Lab simulation traces
│   └── results/                           # Frozen JSON/plot outputs (h1/, h2/, h3/, optical/, paper_telemetry_audit.json)
│
├── data/                                  # Standardized paper datasets
│   ├── from_robot_raw/                    # 36-trial multi-seed factorial runway logs (Arms 1, 3, 4; N=12/arm)
│   ├── step0_duration_sweep_all12/        # 480 Step-0 physical step-response trials across all 12 servos
│   ├── step0_duration_sweep/              # Initial 4-calf Step-0 duration sweep (160 files)
│   ├── mitigation_suite/                  # Matched-voltage in_air/standing traces & 8-trial ABBA runway suite
│   └── actuator_calibration/              # Final & pre-final servo characterisation datasets
│
├── DATA/                                  # Curated paper datasets, run archives & timing analysis scripts
├── hardware_run_log/                      # Chronological development runs & bug analyses (v3 to v192)
├── docs/                                  # Deep-dive docs, ONNX contracts, architecture figures & legacy archives
├── media/                                 # Physical hardware demo videos (static & dynamic obstacle avoidance)
├── isaac_sim_assets/                      # Physics-calibrated URDF (pug.urdf) & STL meshes for Isaac Sim
├── ve_data_training/                      # SYNLOCO-VE MLP velocity estimator training & ONNX export
└── pug_rl/                                # Archived MuJoCo / Stable-Baselines3 prototype stack
```

### Documentation Index

| Document | Audience | Contents |
|---|---|---|
| [`docs/HARDWARE_BENCHMARKS.md`](docs/HARDWARE_BENCHMARKS.md) | **Paper Reviewers** | H1 Step-0 `480`-trial timing, H2 calibrated observer ($O_\text{cal}$), 36-trial Tables V–VI + ANOVA proof (`< 10^-15`), standing-load & ABBA suites, future encoder/AprilTag plan |
| [`docs/HARDWARE_REFERENCE.md`](docs/HARDWARE_REFERENCE.md) | **Robotics Engineers** | Hardware specs, active PMTG/PWM envelopes (`v185–v192`), IMU `+90° CCW` & servo sign conventions, unloaded/loaded servo dynamics, ROS overrides & Gazebo/Isaac Sim usage |
| [`docs/ISAAC_LAB_MIGRATION.md`](docs/ISAAC_LAB_MIGRATION.md) | **RL Engineers** | Why Isaac Lab replaced MuJoCo/MJX, `9D -> 16D` PMTG architecture deltas, and CPG-RL literature mapping |
| [`docs/ARTIFACT_CONTRACT.md`](docs/ARTIFACT_CONTRACT.md) | **Implementers** | Exact ONNX tensor shapes, observation/action contracts, and startup assertions |
| [`MATHEMATICS.md`](MATHEMATICS.md) | **Reviewers / Engineers** | Coupled 12-oscillator Hopf CPG, PMTG transforms, per-leg 4-bar cubic polynomials & bilinear discretization |
| [`COMMANDS.md`](COMMANDS.md) | **Operators** | Day-to-day Jetson and host operational CLI reference |
| [`laptop_nav/README.md`](laptop_nav/README.md) | **SLAM / Nav Users** | Binary UDP wire protocol (`PIMU`/`PSCN`/`PCMD`), `12 m` MS200 SLAM setup, AMCL/A* launch & deadman teleop |
| [`src/README.md`](src/README.md) | **ROS Developers** | ROS Melodic packages, custom runtime nodes & `Hiwonder/ROSpug` modification manifest |
| [`scripts/README.md`](scripts/README.md) & [`scripts/results/h2/README.md`](scripts/results/h2/README.md) | **Reproducibility** | Dual-network SSH topology, H1–H3 & mitigation execution pipelines, and 5-fold H2 CV selection report |
| [`data/step0_duration_sweep_all12/README.md`](data/step0_duration_sweep_all12/README.md) | **Paper Reviewers** | Whole-body 480-trial Step-0 duration sweep dataset and statistical protocol |
| [`hardware_run_log/DEBUGGING_CHRONICLE.md`](hardware_run_log/DEBUGGING_CHRONICLE.md) & [`hardware_run_log/v192_verified_30s_yaw_trim_0.07/README.md`](hardware_run_log/v192_verified_30s_yaw_trim_0.07/README.md) | **Recruiters / Reviewers** | Chronological sim-to-real root causes (`Bugs 9–29`) and verified 30 s straight-line run breakdown |
| [`ve_data_training/README.md`](ve_data_training/README.md) & [`pug_rl/README.md`](pug_rl/README.md) | **Archival / Auxiliary** | SYNLOCO-VE estimator training & ONNX export, plus archived MuJoCo/SB3 stack docs |

---

## Attribution & Key References

### Associated Paper & Codebases
- **Research Paper:** *Diagnosing and Characterizing Actuator Latency and Estimation Mismatch in Low-Cost Servo-Actuated Quadruped Locomotion* (manuscript under preparation for IEEE/RSS evaluation; raw datasets, audit scripts, and statistical tests are hosted in this repository).
- **Upstream Hardware Platform & ROS Stack:** Based on **[Hiwonder/ROSpug](https://github.com/Hiwonder/ROSpug)** with custom CPG-RL runtime, LiDAR navigation, and Wi-Fi SLAM offload extensions documented in [`src/README.md`](src/README.md) ([HTS-30HS Servo Specifications](https://www.hiwonder.com/products/hts-30hs)).
- **Companion RL Training Repo:** [`ChaitanyaParate/rospug_isaac_lab`](https://github.com/ChaitanyaParate/rospug_isaac_lab) (NVIDIA Isaac Lab environments, `ActuatorNetMLP`, RTX LiDAR, and multi-seed PPO training).
- **Companion Simulation Deployment Repo:** [`ChaitanyaParate/rospug-isaac-sim-deployment`](https://github.com/ChaitanyaParate/rospug-isaac-sim-deployment) (NVIDIA Isaac Sim + ROS 2 Jazzy deployment with working low-level joint control, high-level dynamic obstacle avoidance, 2D SLAM mapping, and autonomous navigation).

### Key Literature Cited in Manuscript

- **Sim-to-Real, Actuator Delays & Parallel RL Training:**
  - Tan et al. (2018), *Sim-to-Real: Learning Agile Locomotion for Quadruped Robots*, RSS XIV ([doi:10.15607/RSS.2018.XIV.010](https://doi.org/10.15607/RSS.2018.XIV.010))
  - Hwangbo et al. (2019), *Learning Agile and Dynamic Motor Skills for Legged Robots*, Science Robotics ([doi:10.1126/scirobotics.aau5872](https://doi.org/10.1126/scirobotics.aau5872))
  - Lee et al. (2020), *Learning Quadrupedal Locomotion over Challenging Terrain*, Science Robotics ([doi:10.1126/scirobotics.abc5986](https://doi.org/10.1126/scirobotics.abc5986))
  - Kumar et al. (2021), *RMA: Rapid Motor Adaptation for Legged Robots*, RSS XVII ([doi:10.15607/RSS.2021.XVII.011](https://doi.org/10.15607/RSS.2021.XVII.011))
  - Bouteiller et al. (2021), *Reinforcement Learning with Random Delays*, ICLR ([OpenReview](https://openreview.net/pdf/744fcf663d9a7335f90ed1ec81d97b3661166e56.pdf))
  - Rudin et al. (2022), *Learning to Walk in Minutes Using Massively Parallel Deep Reinforcement Learning*, CoRL / PMLR 164 ([PMLR](https://proceedings.mlr.press/v164/rudin22a.html))
- **CPG / PMTG Locomotion & Cost-Constrained Quadrupeds:**
  - Iscen et al. (2018), *Policies Modulating Trajectory Generators (PMTG)*, CoRL / PMLR 87 ([PMLR](https://proceedings.mlr.press/v87/iscen18a.html))
  - Bellegarda & Ijspeert (2022), *CPG-RL: Learning Central Pattern Generators for Quadruped Locomotion*, IEEE RA-L ([doi:10.1109/LRA.2022.3218167](https://doi.org/10.1109/LRA.2022.3218167))
  - Wu, Zhang & Wang (2026), *A Unified CPG-Based and Multi-Agent Control Framework for Low-Cost Quadruped Robots*, PLOS ONE ([doi:10.1371/journal.pone.0356505](https://doi.org/10.1371/journal.pone.0356505))
  - Weddington, Ölveczky & Baccus (2026), *Reinforcement Learning on Cost-Constrained Quadrupedal Hardware*, arXiv ([arXiv:2607.26434](https://arxiv.org/abs/2607.26434))
- **Legged State Estimation:**
  - Bloesch et al. (2013), *State Estimation for Legged Robots on Unstable and Slippery Terrain*, IROS ([doi:10.1109/IROS.2013.6697236](https://doi.org/10.1109/IROS.2013.6697236))
  - Hartley et al. (2020), *Contact-Aided Invariant Extended Kalman Filtering for Robot State Estimation*, IJRR ([doi:10.1177/0278364919894385](https://doi.org/10.1177/0278364919894385))
