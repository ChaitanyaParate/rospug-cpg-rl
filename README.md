# ROSPug RL

Reinforcement learning locomotion pipeline for the **Hiwonder ROSpug** 12-DOF quadruped robot. The base ROS Melodic catkin workspace in [`src/`](src/) is cloned from the official **[Hiwonder/ROSpug](https://github.com/Hiwonder/ROSpug)** repository, with new files added (primarily in `src/pug_bringup/` and `src/pug_description/`) and upstream configuration, URDF, and driver/bringup files edited for CPG-RL locomotion and LiDAR navigation.

> **Current code baseline (2026-11-19 — Stage 1 Asymmetric Rear-Swing Omni CPG-RL + Stage 2B Neural Navigation):**
> 1. **Active Stage 1 Policy (`arm1_omni_rear_swing_seed_2026`, `model_2000.pt`, sha `cb35c235`):** 16-dim PMTG absolute-amplitude + dynamic-offset PPO policy (`obs[1, 60] -> actions[1, 16]`) paired with the **Analytical Kinematic CPG Differential Steering & Lateral Crabbing Prior** (`CPG_K_YAW_THIGH = 0.20`, `CPG_K_YAW_HIP = 0.14`, `CPG_K_CRAB_HIP = 1.50`, $v_{x,\text{nom}} = 0.20\text{ m/s}$), **nominal 1st-order actuator observer** (`observer_type = nominal_1st_order`, $\tau = 40\text{ ms}$), and an **asymmetric calf envelope** (`PMTG_CALF_AMP_MIN = 0.38`, `PMTG_CALF_AMP_MAX_FRONT = 0.46`, `PMTG_CALF_AMP_MAX_REAR = 0.75`, `CPG_SWING_PHASE_WARP = 0.0`, `CPG_CALF_EXTRA_LEAD_DEG = 0.0`).
> 2. **Verified Hardware Deployment Calibration (`v192/trial108`, 20 Hz, `cmd_vx = 0.20 m/s`) & Post-`v192` Runtime Refinements:**
>    - **IMU Frame Rotation Fix (`_raw_imu_xy_to_ros`):** Rotates raw `Board.get_imu()` XY readings `+90° CCW` around Z (`(-y, x)`) with rotated `IMU_GYRO_BIAS` / `IMU_ACCEL_BIAS` into ROS body frame (`X=Fwd, Y=Left`), eliminating the phantom `+12.56°` roll bias seen in `v183`.
>    - **Servo Interpolation & Asymmetric Gait Shaping:** Uses `bus_servo_set_position(min(0.015, self._dt), ...)` (`15 ms` move duration), `trot_period_s = 1.25`, `trot_duty_factor = 0.66`, `calf_scale_front = 1.00`, `calf_scale_rear = 0.72`, `calf_swing_limit_front = 0.30`, `calf_swing_limit_rear = 0.28`, `calf_stance_pwm_margin = 12.0` (`536 R / 464 L` stance window around `524 / 476` neutrals), `thigh_offset_trim_front = -0.10`, `thigh_offset_trim_rear = -0.16`, and `k_roll = 0.35`.
>    - **Closed-Loop + Feedforward Yaw Stabilization:** Calibrates residual startup Z-gyro bias (`_imu_gyro_z_bias`) and zeroes heading at stand-up (`_yaw_target_rad`), then applies `_compute_effective_yaw()` with feedforward `yaw_trim`, heading-hold `k_yaw_heading = 0.80`, and `0.45 s`-LPF gyro-Z rate damping `k_yaw_rate = 0.40` (keeping `obs[2] = cmd_yaw` clean). Over a **30.0 s (600-step) continuous walk (`v192/trial108`, logged at `yaw_trim = -0.07`)**, yaw drift stayed within **`+1.66° ± 1.68°`** (end **`+1.36°`**, vs `+52.35°` pre-fix in `v190`), `roll = -0.22° ± 2.75°`, `pitch = -3.01° ± 2.38°`, `loop_dt = 50.00 ms`, `0.00%` action saturation, and **0 recoveries**; launch defaults (`pug_rl_hw.launch`, `pug_highlevel_nav.launch`) were subsequently refined to `yaw_trim = -0.0775` (`pug_rl_node.py` fallback `-0.07`).
>    - **Post-clamp observer feedback (`~observer_use_post_clamp = True`):** `_pwm_to_ctrl_angles(pwm_arr)` inverts post-clamp PWM commands back to hardware `ctrl` angles before updating the software joint observer (`obs[12:36]`).
>    - **Direct neutral-stand torque engagement:** Startup engages torque directly at `stand.d6a` neutral via `bus_servo_set_position(1.0, self._neutral_stand_cmd_list())`, avoiding per-servo `bus_servo_enable_torque()` (`0x0B` unload).
> 3. **Stage 2B High-Level Autonomous Navigation (`pug_highlevel_nav.launch`):** Runs `pug_highlevel_controller.py` (`highlevel_nav_policy.onnx` at 4 Hz, 48-dim obs with 36 LiDAR sectors over `[-100°, +100°]` and `~lidar_max_dist = 3.5 m` parity, plus 10 Hz LiDAR safety reflexes and clear-corridor deadband filter) publishing `/cmd_vel` to `pug_rl_node.py` (`use_dynamic_cmd_vel:=true`, `k_yaw_heading = 0.0`, `k_yaw_rate = 0.30`, `yaw_trim = -0.0775`).
> 4. **Wi-Fi Offloaded 2D SLAM & Navigation ([`laptop_nav/`](laptop_nav/README.md) + `pug_hw_wifi_offload.launch`):** Offloads `slam_toolbox`, `nav2_amcl`, `map_server`, global A* planning, and `rospug_sim` navigation onto the laptop (ROS 2 Jazzy) over a lightweight binary UDP bridge (`PIMU`/`PSCN` $\to$ `:55001`, `PCMD` $\leftarrow$ `:55002`) with a dedicated `12.0 m` MS200 filter (`laser_filter_slam.yaml`), hold-to-move deadman teleop (`teleop_hold.py`), and on-board Stage 2B RL obstacle-avoidance fallback on the Jetson (`pug_wifi_bridge_robot.py`).
> 5. **RSS 2027 Characterization & Benchmarks (Preserved):** Complete empirical hardware characterization including the **Calibrated 2nd-Order Observer ($O_\text{cal}$)** ablation ($\omega_n = 22.492\text{ rad/s}, \zeta = 0.889$; Wilcoxon $p = 0.03125$; see [`scripts/results/h2/README.md`](scripts/results/h2/README.md)), **Whole-Body Timing Sweep (Step 0)** ($t_{50\%}(D) = 58.95 + 0.350 D\text{ ms}$; see [`data/step0_duration_sweep_all12/`](data/step0_duration_sweep_all12/README.md)), **36-Trial Multi-Seed Factorial Benchmark** ([`data/from_robot_raw/`](data/from_robot_raw/)), **36-Trial Bottleneck & FK Audit** ([`scripts/results/paper_telemetry_audit.json`](scripts/results/paper_telemetry_audit.json)), **Matched-Voltage Unloaded vs. Standing-Load Suite** ([`data/mitigation_suite/matched_voltage_summary.json`](data/mitigation_suite/matched_voltage_summary.json)), and **Counterbalanced 8-Trial ABBA Runway Validation** ([`data/mitigation_suite/runway_abba_summary.json`](data/mitigation_suite/runway_abba_summary.json)).
>
> **VE (Velocity Estimator):** The SYNLOCO-VE MLP estimator is trained and integrated at `src/pug_bringup/scripts/exported/ve_best_scripted.onnx`. Standard baseline deployment keeps `use_learned_ve:=false` (commanded-proxy mode `lin_vel = [cmd_vx, 0, 0]`) for strict training distribution alignment (`use_learned_ve:=true` activates the 50-step / 2.5 s neural estimator). See [`docs/ARTIFACT_CONTRACT.md`](docs/ARTIFACT_CONTRACT.md).
>
> **(Legacy, archived):** Earlier versions used MuJoCo + Stable-Baselines3 and an 8-dim residual delta architecture; preserved in `docs/` and `pug_rl/`.

The policy uses a **16-dim action space** — 4× thigh amplitude, 4× signed hip command, 4× calf amplitude, and 4× thigh offset — decoded with the same bounded sigmoid/tanh transforms in training and deployment. The observation space is **60-dimensional**. Thigh commands use Isaac's mirrored joint-local signs in simulation; hardware commands use a common forward-positive convention, with left/right PWM polarity handled in `_action_to_pwm()`. Calf signs likewise differ by coordinate layer: Isaac uses `CALF_SIGN`, while deployment uses the calibrated per-leg cubic PWM maps.
- **MLP (feedforward)** — RSL-RL PPO — deployed on the 20 Hz hardware control loop.

---

## 📚 Documentation Index


### Active Stack

| Document | Description |
|---|---|
| **[README.md](README.md)** ← *you are here* | Top-level overview, architecture, hardware characterisation, run log table |
| **[PRE_RUN_CHECKLIST.md](PRE_RUN_CHECKLIST.md)** | Pre-flight readiness audit, P1 Step 0 status, and P2 observer reconciliation |
| **[docs/ARTIFACT_CONTRACT.md](docs/ARTIFACT_CONTRACT.md)** | **Artifact Contract**: Strict dimensional specifications, observation/action mappings, and startup assertions |
| **[MATHEMATICS.md](MATHEMATICS.md)** | Unified mathematical specification of CPG, PMTG, four-bar kinematics, observers, and control loops |
| **[laptop_nav/README.md](laptop_nav/README.md)** | **Wi-Fi Offloaded 2D SLAM & Navigation**: Binary UDP Jetson $\leftrightarrow$ Laptop ROS 2 Jazzy (`slam_toolbox`, AMCL, A*, hold-to-move teleop, Stage 2B RL fallback) |
| [scripts/README.md](scripts/README.md) | Experimental protocol suite (H1 Actuator Benchmarks, H2 Observer Identification, H3 Factorial Locomotion, and Pre-flight Optical Validation) |
| [scripts/results/h2/README.md](scripts/results/h2/README.md) | **H2 Results Report**: 5-fold CV, held-out evaluation ($p=0.03125$), physical actuator lag analysis, and 2nd-order observer deployment |
| [scripts/results/h2/observer_reconciliation_summary.json](scripts/results/h2/observer_reconciliation_summary.json) | Shared observer (Option B) vs per-calf (Option A) provenance and statistical audit |
| [hardware\_run\_log/README.md](hardware_run_log/README.md) | Master hardware log index (`v3` to `v192`), root-cause analyses, and recent trial progression |
| [hardware\_run\_log/v192\_verified\_30s\_yaw\_trim\_0.07/README.md](hardware_run_log/v192_verified_30s_yaw_trim_0.07/README.md) | **Verified 30s Production Baseline (`trial108`)** — `yaw_trim=-0.07`, `k_yaw_heading=0.80`, `k_yaw_rate=0.40`, end yaw `+1.36°` |
| [hardware\_run\_log/v70/README.md](hardware_run_log/v70/README.md) | **Historic best run (v70)** — ONNX VE active (Note: preceded major kinematics & IMU fixes) |
| [hardware\_run\_log/v70/v70\_log\_analysis.md](hardware_run_log/v70/v70_log_analysis.md) | Deep-dive: first/second half, per-recovery before/after, quarter trends, servo health |
| [hardware\_run\_log/v69/README.md](hardware_run_log/v69/README.md) | v69 run (66.9s) — baseline before VE + hip penalty, v69 vs v70 comparison |

### Data & Experiments

| Document | Description |
|---|---|
| [DATA/README.md](DATA/README.md) | Data directory index — all experiments, datasets, and tracking files |
| [data/from_robot_raw/](data/from_robot_raw/) | **36-Trial Hardware Locomotion Dataset**: Complete factorial replication across 3 arms $\times$ 4 seeds $\times$ 3 repeats (36 `.jsonl` runs, 400 steps each) |
| [data/mitigation_suite/](data/mitigation_suite/) | **Post-Audit Mitigation Suite**: Matched-voltage `in_air` vs. `on_ground_standing` actuator characterization ([`matched_voltage_summary.json`](data/mitigation_suite/matched_voltage_summary.json)) + counterbalanced 8-trial ABBA runway validation ([`runway_abba/`](data/mitigation_suite/runway_abba/), [`runway_abba_summary.json`](data/mitigation_suite/runway_abba_summary.json)) |
| [scripts/results/paper_telemetry_audit.json](scripts/results/paper_telemetry_audit.json) | **36-Trial Bottleneck & FK Audit**: Calf clamp pinning, $\|\Delta\mathrm{PWM}\|$ microstep, observer-vs.-post-clamp MAE, and 2-link planar FK audit |
| [data/step0_duration_sweep_all12/README.md](data/step0_duration_sweep_all12/README.md) | **Step 0 Timing Dataset**: 480 physical step-response trials across all 12 servos ($D \in \{10,25,50,100\}$~ms) |
| [DATA/05\_tracking\_experiment/README.md](DATA/05_tracking_experiment/README.md) | M1 open-loop four-bar calf tracking experiment (Cubic vs Linear mapping) |
| [DATA/03\_hardware\_runs/v49.../README.md](DATA/03_hardware_runs/v49_first_rl_walk/README.md) | v49 first real RL walk dataset |
| [DATA/04\_open\_loop\_runs/v44.../README.md](DATA/04_open_loop_runs/v44_stable_trot_walk/README.md) | v44 stable open-loop trot & walk |

### Actuator Data

| Document | Description |
|---|---|
| [data/actuator\_calibration/final\_dataset/README.md](data/actuator_calibration/final_dataset/README.md) | Final actuator characterisation dataset used for sim-to-real calibration |
| [data/actuator\_calibration/pre\_final\_dataset/README.md](data/actuator_calibration/pre_final_dataset/README.md) | Pre-final dataset (legacy, superseded) |

### Legacy (Archived — preserved for research paper)

| Document | Description |
|---|---|
| [docs/legacy/LEGACY\_TRAINING.md](docs/legacy/LEGACY_TRAINING.md) | SB3/MuJoCo training history, MLP and LSTM training phases (Phases 1–8) |
| [docs/legacy/LEGACY\_DEPLOYMENT.md](docs/legacy/LEGACY_DEPLOYMENT.md) | Old direct-Python ROS deployment flow (SB3 `.zip` models) |
| [pug\_rl/README.md](pug_rl/README.md) | Legacy MuJoCo/SB3 RL stack documentation |

---

## Architecture

![Coupled Hopf CPG Equation](pug_rl/12-Oscillator_Coupled_Hopf_CPG_Network.png)

Two separate environments keep the RL training stack and the ROS deployment stack independent:

| Environment | Location | Base | Purpose |
|---|---|---|---|
| **Isaac Lab training** | `~/rospug` (Isaac Lab extension) | Ubuntu 24.04, Python 3.10, CUDA | RSL-RL PPO training, Isaac Sim physics, TensorBoard |
| **ROS deployment** | `~/rospug-cpg-rl` (this repo) | Ubuntu 18.04 + ROS Melodic (Jetson Nano) | Hardware inference, servo control, IMU, telemetry |
| **Wi-Fi SLAM & Nav offload** | `~/rospug-cpg-rl/laptop_nav/` | Ubuntu 24.04 + ROS 2 Jazzy (Laptop) | Offloaded `slam_toolbox` mapping, AMCL localization, A* global planning, deadman teleop |

> **Docker containers** (`docs/legacy/docker/Dockerfile` / `docs/legacy/docker/Dockerfile.train`) exist and are kept for reference, but active development uses the native Isaac Lab venv (`~/isaacsim-env`) for training and the Jetson's native ROS Melodic for deployment.

### Software Actuator Observer: The Missing Encoder Solution

**Question:** *There is no real-time servo feedback during locomotion on hardware, so what is the RL policy actually receiving for its joint position observations (`obs[12:24]`) and joint velocities (`obs[24:36]`)?*

Unlike high-end quadrupeds that use dedicated 1 kHz CAN or EtherCAT joint encoders, ROSPug uses low-cost serial bus PWM servos (Hiwonder LX-16A / HTS-30HS) connected via a single half-duplex daisy-chained UART bus. On the ROS deployment node, polling all 12 servos sequentially requires approximately 20.1 ms per transaction (including Python/ROS software framing and reply-parsing overhead), totaling ~241 ms for a full sequential poll—far exceeding the 50-ms (20 Hz) control period. A dedicated single-servo diagnostic loop in the Step 0 tests achieved a host-side logging rate of ~500 Hz (2-ms log interval), but this represents the host polling/logging rate rather than verified fresh arrivals from the servo firmware. Whether an optimized C++ bulk-read driver could bring sequential readback within the 50-ms budget remains untested. Under the current deployment driver, **both Isaac Lab simulation and the onboard ROS node (`pug_rl_node.py`) mathematically estimate** physical joint states $\hat{q}[k]$ and $\dot{\hat{q}}[k]$ using a **Software Actuator Observer**.

#### 1. Historical Nominal Baseline (1st-Order LPF, $\tau = 40\text{ ms}$)
Previously, both stacks approximated actuator dynamics with an Exponential Moving Average (EMA) derived from a 1st-order transfer function $H(s) = \frac{1}{\tau s + 1}$ with nominal $\tau = 40\text{ ms}$:
```python
# Nominal 1st-order observer (legacy fallback)
alpha = dt / (actuator_tau + dt)
obs_joint_pos = (1.0 - alpha) * obs_joint_pos + alpha * target_cmd
```
While computationally trivial, physical telemetry revealed that this 40 ms model was **more than 2× faster than physical reality**, underestimating phase lag at 2–3 Hz gait frequencies and causing severe foot-ground collisions and premature swing termination.

#### 2. Calibrated 2nd-Order Observer ($O_\text{cal}$, Model C) — *Hypothesis H2 Verified*
Through the rigorous [Hypothesis H2 Experimental Protocol](scripts/results/h2/README.md) and [Observer Reconciliation](scripts/results/h2/observer_reconciliation_summary.json) evaluated across held-out waveforms per calf:
1. **Dominant Factor (50-ms Discrete Timing Shift):** Introducing a 1-sample (50 ms) discrete delay to the nominal 40-ms filter accounts for **48.1% to 61.4%** of the baseline prediction-error reduction across all four calves. Post-shift first-order time constants collapse from $\sim 86\text{--}108$~ms down to 38.7~ms (FL), 45.0~ms (FR), 39.6~ms (BL), closely matching the nominal 40-ms configured filter.
2. **2nd-Order Dynamics Selection & Held-Out Performance:** 5-fold cross-validation on calibration waveforms selected a continuous 2nd-order LTI model:
   $$H(s) = \frac{\omega_n^2}{s^2 + 2\zeta\omega_n s + \omega_n^2}$$
   The deployed shared observer parameters ($\omega_n = 22.492\text{ rad/s}, \zeta = 0.889$) evaluate on five held-out profiles per calf with a one-sided Wilcoxon signed-rank test ($p = 0.03125, n=5$ per calf, minimum achievable $p$ indicating directional consistency) vs the nominal 40-ms baseline:
   - **Front-Left (FL):** $1.851^\circ \to 0.915^\circ$ MAE (**50.6% error reduction**)
   - **Front-Right (FR):** $1.850^\circ \to 0.702^\circ$ MAE (**62.1% error reduction**)
   - **Back-Left (BL):** $1.922^\circ \to 0.921^\circ$ MAE (**52.1% error reduction**)
   - **Back-Right (BR):** $2.447^\circ \to 1.197^\circ$ MAE (**51.1% error reduction**)
3. **The Back-Right (BR) Outlier & Parameter Sharing Cost:** The BR calf is a physical outlier ($\tau = 58.9$~ms post-shift, $\omega_n = 13.68$~rad/s). Per-calf customization achieves $0.804^\circ$ MAE on BR—an additional 32.8% reduction relative to the shared observer ($0.804^\circ$ vs $1.197^\circ$), or 16.0 percentage points relative to nominal (67.1% vs 51.1%). The shared model's ~49% higher error on BR represents the empirical cost of parameter sharing across heterogeneous units.
4. **Exact Bilinear Discretization ($\Delta t = 50\text{ ms}$, $20\text{ Hz}$):**
   $$y[k] = b_0 u[k] + b_1 u[k-1] + b_2 u[k-2] - a_1 y[k-1] - a_2 y[k-2]$$
   - $b_0 = b_2 = 0.1365233$, $b_1 = 0.2730467$
   - $a_1 = -0.5905296$, $a_2 = 0.1366229$
   - **DC Unity Gain:** $H(1) = \frac{b_0 + b_1 + b_2}{1 + a_1 + a_2} \equiv 1.000000$, guaranteeing zero steady-state tracking offset.

Both Isaac Lab (`rospug_env.py`) and ROS hardware deployment (`pug_rl_node.py` via `pug_rl_hw.launch`) support both observers: `pug_rl_hw.launch` defaults to `observer_type:=nominal_1st_order` to match the active Stage 1 omnidirectional policy (`arm1_omni_rear_swing_seed_2026`), while `observer_type:=calibrated_2nd_order` (`observer_wn:=22.492`, `observer_zeta:=0.889`) enables the bilinear 2nd-order difference equation for Arm 4 / matched-observer benchmarks. In both modes, `~observer_use_post_clamp` defaults to `True` (`_pwm_to_ctrl_angles()`) so the observer tracks post-clamp dispatched commands.

---

### Step 0: Whole-Body Move Duration & Timing Characterization (All 12 Servos)

To characterize the physical timing structure associated with the observed 50-ms sample shift, we conducted a systematic whole-body step-response sweep across **all 12 digital bus servos** on the robot (all 4 hips, 4 thighs, and 4 calves). Movements of duration $D \in \{10, 25, 50, 100\}$~ms were commanded at fixed amplitude ($\pm 0.10$~rad, commanded as $\pm 21$ PWM ticks), with five repetitions per direction, yielding **480 physical step-response trials** ([`data/step0_duration_sweep_all12/`](data/step0_duration_sweep_all12/README.md)).

#### 1. Empirical Hybrid Decomposition
Pooling all 480 trials, the 50% response time follows:
$$t_{50\%}(D) = 58.95\,\text{ms} + 0.350 \cdot D \quad (R^2 = 0.454)$$

| Joint Group | $N$ Trials | Base Intercept $t_0$ (ms) | Firmware Ramp Slope ($\alpha$) | $R^2$ Fit | Mechanical Coupling |
|:---|:---:|:---:|:---:|:---:|:---|
| **Calves** | 160 | **59.10 ms** | **0.343** | 0.417 | Asymmetric 4-bar linkage |
| **Thighs** | 160 | **59.96 ms** | **0.333** | 0.485 | Direct-drive sagittal horn |
| **Hips** | 160 | **57.78 ms** | **0.374** | 0.468 | Direct-drive lateral horn |
| **OVERALL (Whole Robot)** | **480** | **58.95 ms** | **0.350** | **0.454** | Full 12-DOF actuation system |

The regression intercept $t_0$ is uniform to within **$\pm 1.2$~ms** across all joint groups, demonstrating a common fixed timing component shared across joints. Motion onset latency is separately measured at $t_\text{onset} \approx 39\text{--}47$~ms. At the nominal 20 Hz control rate ($D = 50$~ms), the 90% settling time is **$107.47 \pm 16.85$~ms** (~2 control steps).

#### 2. Physical Interpretation & Modeling Boundaries
- **Fixed Intercept Identification:** The regression intercept $t_0 = 58.95$~ms conflates software framing, serial bus transmission, and internal servo mechanical rise to the 50% position; these contributions are not independently identified by this experiment.
- **Rate-Limiting at Small $D$:** The LX-16A servo is rate-limited: at 7.4 V, datasheet speed (0.14–0.19 s per 60°) implies a 0.10 rad move requires 13–18 ms at full speed. At $D = 10$~ms, the command exceeds maximum physical speed, placing 10-ms data points in a rate-saturated regime where $t_{50\%}$ is not linearly related to $D$. A piecewise fit is physically grounded; linear regression is a first-order approximation.
- **Theoretical Slope:** An ideal linear velocity ramp over $D$ predicts slope $\alpha = 0.5$ for $t_{50\%}$; the fitted bootstrap 95% CI $[0.29, 0.41]$ excludes 0.5, indicating non-linear firmware interpolation or register readback lag.
- **Tick Scale Discrepancy:** The experiment commanded $\pm 21$ PWM ticks, whereas 0–1000 ticks over 240° maps 0.10 rad $\approx 24$ ticks (under the 240° driver scale; 21 ticks ≈ 0.088 rad); the actual physical step amplitude was ~12% smaller than intended (≈0.088 rad).
- **Grouped Uncertainty:** The slope CI $[0.29, 0.41]$ was bootstrapped over the 480 trials. Because these trials span only 12 physical servos, a servo-level grouped bootstrap or mixed-effects regression provides a more conservative uncertainty bound.

---

### 🏁 Multi-Seed Closed-Loop Hardware Locomotion Benchmark (36 Trials)

To evaluate whether incorporating the identified plant delay and calibrated observer into simulation transfers to physical locomotion, we deployed retrained 16-dimensional PMTG policies across three experimental configurations on the physical ROSpug at 20~Hz. Locomotion trials were conducted across **four independent training seeds** ($s \in \{42, 101, 2026, 31415\}$) with **three repeated physical executions per seed** ($N=12$ trials per configuration, **36 physical trials total**; logged in [`data/from_robot_raw/`](data/from_robot_raw/)) on a straight 5.0-m rubber runway at commanded $v_x = 0.20$~m/s.

#### 1. Standardized Runway Protocol
- **Duration & Windows:** All trials executed under a standardized 20.0-s duration protocol (400 policy steps at 20 Hz). The initial 3.0~s (steps 1–60) of gait initiation and velocity ramp were excised, leaving a **17.0-s steady-state active evaluation window (steps 61–400, 340 steps)** over which all attitude, heading, action rate, and latency metrics were calculated.
- **Runway Safety Buffer:** At 0.20~m/s, 20.0~s corresponds to a theoretical forward displacement of 4.0~m, leaving a 1.0-m safety margin on the 5.0-m runway. All 36 trials completed uninterrupted within runway boundaries with **zero manual repositioning, stalls, or falls**.
- **Block Schedule & Voltage Threshold:** Trials were run in interleaved seed blocks ($[\text{Arm 1} \to \text{Arm 3} \to \text{Arm 4}]$ per seed) separated by a mandatory 60-second motor cooldown window. Battery pack voltage was verified prior to each trial to enforce $V_\text{pack} \ge 12.0$~V.
- **Disclosed Confound (Fixed Treatment Ordering):** Because the execution order within each interleaved block was fixed ($\text{Arm 1} \to \text{Arm 3} \to \text{Arm 4}$), Arm~4 systematically executed third in every block, facing minor progressive pack voltage reduction ($12.20 \to 12.16 \to 12.12$~V) and potential motor thermal accumulation; full trial randomization across arms remains an open experimental confound.

#### 2. Reconciled Benchmark Results (Table V)
*Values are sample mean $\pm$ sample standard deviation across all $N=12$ physical executions per arm ($ddof=1$, divisor $N-1=11$). Audited from the raw `.jsonl` logs in [`data/from_robot_raw/`](data/from_robot_raw/) (see also [`scripts/paper/audit_paper_telemetry.py`](scripts/paper/audit_paper_telemetry.py) and [`scripts/results/paper_telemetry_audit.json`](scripts/results/paper_telemetry_audit.json)).*

| Metric | Arm 1 Baseline | Arm 3 Fixed 50-ms Delay | Arm 4 Treatment (50-ms + 2nd-Ord) |
|:---|:---:|:---:|:---:|
| **Training Delay** | Nom. delay ($\mathcal{U}[16.5\text{--}40]$\,ms) | Fixed 50\,ms | Fixed 50\,ms |
| **Deployed Observer** | 1st-Order Nominal | 1st-Order Nominal | Calibrated 2nd-Order |
| **Steps Completed** | 400 (20.0\,s) | 400 (20.0\,s) | 400 (20.0\,s) |
| **Falls / Recoveries** | 0 / 0 | 0 / 0 | 0 / 0 |
| **Start Voltage ($V_\text{pack}$)** | $12.20 \pm 0.13$\,V | $12.16 \pm 0.11$\,V | $12.12 \pm 0.09$\,V |
| **Roll RMS ($^\circ$)** | $2.97 \pm 0.79$ | $2.90 \pm 0.88$ | $3.15 \pm 0.68$ |
| **Peak Roll ($^\circ$)** | $6.11 \pm 1.03$ | $6.02 \pm 1.08$ | $6.42 \pm 0.85$ |
| **Pitch RMS ($^\circ$)** | $2.19 \pm 0.19$ | $2.25 \pm 0.45$ | $2.16 \pm 0.24$ |
| **Pitch Mean ($^\circ$)** | $-0.64 \pm 0.89$ | $-0.16 \pm 1.18$ | $+0.12 \pm 0.86$ |
| **Pitch Fluctuation SD$^\dagger$ ($^\circ$)** | $1.92 \pm 0.11$ | $1.98 \pm 0.22$ | $2.00 \pm 0.15$ |
| **Yaw Drift Rate ($^\circ$/s)** | $2.07 \pm 1.02$ | $2.18 \pm 0.61$ | $3.05 \pm 0.85$ |
| **Net Heading Drift ($^\circ$)** | $+35.13 \pm 17.40$ | $+37.11 \pm 10.42$ | $+51.77 \pm 14.44$ |
| **Action Rate $\|\Delta a\|$** | $0.685 \pm 0.140$ | $0.689 \pm 0.135$ | $\mathbf{0.487 \pm 0.067}$ |
| **ORT Inference Latency** | $0.34 \pm 0.03$\,ms | $0.35 \pm 0.05$\,ms | $0.33 \pm 0.02$\,ms |
| **Total Control Loop Time** | $6.17 \pm 0.11$\,ms | $6.25 \pm 0.14$\,ms | $6.30 \pm 0.07$\,ms |

$^\dagger$*Sample standard deviation of pitch over active walking, separating steady-state pitch bias from oscillatory body rocking.*

#### 3. Seed-Level Breakdown & Hierarchical Variance (Table VI)
*Mean $\pm$ within-seed sample standard deviation across $n=3$ repeated physical executions ($ddof=1$, divisor $n-1=2$).*

| Arm | Seed | Roll RMS ($^\circ$) | Peak Roll ($^\circ$) | Net Drift ($^\circ$) | Action Rate $\|\Delta a\|$ |
|:---|:---:|:---:|:---:|:---:|:---:|
| **Arm 1** | 42    | $3.18 \pm 0.52$ | $6.62 \pm 0.82$ | $+49.9 \pm 5.6$ | $0.854 \pm 0.044$ |
| **Arm 1** | 101   | $3.41 \pm 0.83$ | $6.55 \pm 1.00$ | $+31.9 \pm 4.3$ | $0.633 \pm 0.036$ |
| **Arm 1** | 2026  | $3.09 \pm 1.10$ | $6.00 \pm 1.45$ | $+10.4 \pm 3.5$ | $0.505 \pm 0.024$ |
| **Arm 1** | 31415 | $2.22 \pm 0.21$ | $5.28 \pm 0.60$ | $+48.3 \pm 9.3$ | $0.747 \pm 0.050$ |
| **Arm 3** | 42    | $3.39 \pm 0.19$ | $6.67 \pm 0.30$ | $+27.2 \pm 3.3$ | $0.591 \pm 0.002$ |
| **Arm 3** | 101   | $2.77 \pm 1.13$ | $5.42 \pm 1.19$ | $+35.4 \pm 8.2$ | $0.656 \pm 0.021$ |
| **Arm 3** | 2026  | $2.53 \pm 1.15$ | $5.78 \pm 1.22$ | $+50.3 \pm 3.0$ | $0.907 \pm 0.037$ |
| **Arm 3** | 31415 | $2.93 \pm 1.01$ | $6.20 \pm 1.43$ | $+35.6 \pm 9.6$ | $0.603 \pm 0.013$ |
| **Arm 4** | 42    | $2.85 \pm 0.49$ | $5.97 \pm 0.70$ | $+39.9 \pm 3.9$ | $0.394 \pm 0.021$ |
| **Arm 4** | 101   | $2.68 \pm 0.13$ | $5.87 \pm 0.21$ | $+69.1 \pm 4.4$ | $0.564 \pm 0.022$ |
| **Arm 4** | 2026  | $3.51 \pm 0.73$ | $6.90 \pm 0.99$ | $+39.5 \pm 9.5$ | $0.479 \pm 0.022$ |
| **Arm 4** | 31415 | $3.57 \pm 0.90$ | $6.93 \pm 0.98$ | $+58.6 \pm 7.9$ | $0.509 \pm 0.027$ |

#### 4. Exact Mathematical Reconciliation Proof
Because Table V and Table VI are generated from the identical per-trial dataset with sample standard deviations ($ddof=1$), the ANOVA pooled sample variance identity:
$$s_{\text{all}}^2 = \frac{\sum_{j=1}^{4} 2 s_j^2 + \sum_{j=1}^{4} 3(\bar{x}_j - \bar{x})^2}{11}$$
holds with **zero error up to floating-point precision ($< 10^{-15}$)** across every single metric:
- Arm 1 Net Drift: direct = $17.402058^\circ$, reconciled = $17.402058^\circ$ ($\Delta < 3.6 \times 10^{-15}$)
- Arm 3 Roll RMS: direct = $0.879821^\circ$, reconciled = $0.879821^\circ$ ($\Delta = 0.0$)
- Arm 4 Action Rate: direct = $0.067432$, reconciled = $0.067432$ ($\Delta = 0.0$)

#### 5. Three Experimental Contrasts Analyzed
1. **Arm 3 vs. Arm 4 (Conditional Observer Comparison, Matched 50-ms Delay):**
   - *Comparison conditioned:* Evaluates observer dynamics under identical fixed 50-ms simulation delay, subject to the fixed execution-order confound ($\text{Arm 1} \to \text{Arm 3} \to \text{Arm 4}$).
   - *Key finding:* The calibrated second-order observer is associated with a **29.3% lower policy action rate** across seed means ($0.487 \pm 0.071$ vs $0.689 \pm 0.148$), though this difference does not reach statistical significance at the 0.05 level (paired $t$-test $p = 0.083$; Welch $t$-test $p = 0.064$). Seed-level tests did not detect statistically significant attitude differences (Roll RMS paired $p = 0.528$; Pitch RMS paired $p = 0.697$).
   - *Trade-off:* Action smoothing is accompanied by **39.9% higher yaw drift rate** ($3.05 \pm 0.85^\circ$/s vs $2.18 \pm 0.61^\circ$/s; net drift $+51.8^\circ$ vs $+37.1^\circ$; paired $p = 0.222$) and **8.6% higher Roll RMS** ($3.15 \pm 0.68^\circ$ vs $2.90 \pm 0.88^\circ$).
2. **Arm 1 vs. Arm 3 (Plant Delay Effect, Fixed 1st-Order Observer):**
   - *Ablation isolated:* Training delay ($\mathcal{U}[16.5, 40]$\,ms vs fixed 50\,ms) holding observer fixed.
   - *Key finding:* Descriptive posture adjustments: Roll RMS is slightly lower ($2.90 \pm 0.88^\circ$ vs $2.97 \pm 0.79^\circ$, -2.4%) and mean pitch centers closer to zero ($-0.16 \pm 1.18^\circ$ vs $-0.64 \pm 0.89^\circ$). However, pitch RMS ($2.25^\circ$ vs $2.19^\circ$) and yaw drift rate ($2.18^\circ$/s vs $2.07^\circ$/s) do not improve. At the seed level ($N=4$), differences fall within cross-seed training variance ($p = 0.84$). Arm 3 improves Roll RMS on 2 seeds and degrades it on 2 seeds.
3. **Arm 1 vs. Arm 4 (Compound Treatment Effect):**
   - *Ablation isolated:* Combined shift of delay matching + calibrated observer.
   - *Key finding:* Yields a 28.9% reduction in action rate ($0.487$ vs $0.685$) alongside 47.3% higher heading drift rate ($3.05^\circ$/s vs $2.07^\circ$/s).

#### 6. Statistical Power & Sample Size Reality
- **Paired Seed-Level Power Analysis:** Statistical inference at the policy level assumes two-sided paired $t$-tests on matched training seeds ($s \in \{42, 101, 2026, 31415\}$). Statistical power is determined by the standard deviation of paired differences ($s_d$).
- **Roll RMS Sample Size:** For Arm 3 vs Arm 4, paired differences are $[-0.54, -0.09, +0.98, +0.64]^\circ$ ($s_d = 0.6889^\circ$). Detecting a subtle $\delta = 0.25^\circ$ difference ($d_z = 0.3628$) at $\alpha=0.05$ with 80% power requires approximately **$N \approx 62$ matched seeds**.
- **Heading Drift Sample Size:** For Arm 3 vs Arm 4, paired drift differences are $[+12.73, +33.73, -10.84, +23.00]^\circ$ ($s_d = 19.0385^\circ$). Detecting a $\delta = 15.0^\circ$ difference ($d_z = 0.7879$) requires approximately **$N \approx 15$ matched seeds** under the same test criteria.
- **Illustrative Rather Than Definitive:** Four seeds are insufficient for a stable estimate of population variance; however, these calculations clearly demonstrate that power requirements diverge substantially between subtle attitude adjustments and coarse heading shifts.
- **Hierarchical Variance Insight:** Across all three configurations, the observed variation between seed-level heading-drift means exceeds the pooled within-checkpoint execution variability, although the magnitude varies across arms: between-seed-mean SD to pooled within-seed SD ratio is $\approx 3.0$ for Arm 1 ($18.4^\circ$ vs $6.1^\circ$), $\approx 1.4$ for Arm 3 ($9.6^\circ$ vs $6.7^\circ$), and $\approx 2.1$ for Arm 4 ($14.6^\circ$ vs $6.8^\circ$). This demonstrates the necessity of multi-seed replication on this platform.

#### 7. Yaw Telemetry & Exploratory IMU Metrics
- **Consistent Leftward Drift:** Across all 36 executions, net heading drift was positive (turning leftward), with seed-level mean heading drift spanning $+10.4^\circ$ to $+69.1^\circ$ (individual trials ranging from $+6.71^\circ$ to $+72.92^\circ$). Because no external ground-truth motion tracking or motion capture was available, path straightness was evaluated strictly by onboard gyroscopic heading rather than an integrated lateral trajectory.
- **Gyro Calibration:** Zero-rate bias was calibrated prior to each run ($< \pm 0.05^\circ$/s stationary drift, or $< 1^\circ$ cumulative over 20s). Dynamic vibration coupling during foot contacts could introduce unmodeled gyro drift.
- **Exploratory Status:** Attitude and heading metrics were exploratory secondary outcomes logged from onboard IMU telemetry because direct forward velocity ground truth was not measurable under uncalibrated wheel odometry and absence of external motion capture.

---

### 🔧 Post-Audit Mitigation Suite: Clamp-Bottleneck Audit, Standing-Load Dynamics & Counterbalanced ABBA Runway (Nov 2026)

1. **36-Trial Clamp-Bottleneck & 2-Link Planar FK Audit ([`scripts/paper/audit_paper_telemetry.py`](scripts/paper/audit_paper_telemetry.py) $\to$ [`scripts/results/paper_telemetry_audit.json`](scripts/results/paper_telemetry_audit.json)):**
   - Legacy rear calf clamps (`BR [470, 505]`, `BL [495, 530]`) pinned rear calves on **83.6%–85.8%** of active walking steps (front `FR [340, 505]`, `FL [495, 660]`: **56.8%–58.4%**), producing `|ΔPWM| ≤ 1` plateaus on **76.7%–78.4%** of rear steps (**55.2%–56.8%** front).
   - Because of clamp saturation, Arm 4's **-29.3%** raw policy action-rate reduction relative to Arm 3 (`0.689 -> 0.487`) attenuated to **-1.1%** in all-12 servo `|ΔPWM|` (`4.939 -> 4.884` PWM/step; calves `4.162 -> 4.165`).
   - Feeding pre-clamp commands to the observer yielded **3.43°–4.06°** (Arms 1/3) and **4.71°–4.79°** (Arm 4) MAE relative to post-clamp calf commands, while legacy rear clamps compressed 2-link planar FK vertical foot excursion from **2.51–2.54 cm** (pre-clamp) to **1.20–1.30 cm** (post-clamp).

2. **Matched-Voltage Unloaded (`in_air`) vs. Standing-Load (`on_ground_standing`) Suite ([`scripts/mitigation/run_matched_voltage_suite.py`](scripts/mitigation/run_matched_voltage_suite.py), [`scripts/mitigation/analyze_mitigation_suite.py`](scripts/mitigation/analyze_mitigation_suite.py) $\to$ [`data/mitigation_suite/matched_voltage_summary.json`](data/mitigation_suite/matched_voltage_summary.json)):**
   - Executed at matched pack voltage (`12.14–12.19 V` unloaded vs. `12.02–12.30 V` standing), spanning 40 Step-0 trials ($D=50\text{ ms}$, $\pm 21\text{ PWM}$) and 20 interleaved 20/40-Hz dynamic wave and gait-replay files per condition across all 4 calves.
   - **Step-0 $D=50\text{ ms}$:** Motion onset $t_\text{first}$ is load-invariant (`45.29 ± 17.76 ms` in-air vs. `44.66 ± 23.26 ms` standing, $\Delta = -0.63\text{ ms}$, Welch $p = 0.892$), whereas 50% rise time $t_{50\%}$ increases under standing load (`77.42 ± 9.01 ms`, $n=40$ $\to$ `105.07 ± 59.22 ms`, $n=31$ reaching 50%, $\Delta = +27.65\text{ ms}$, Welch $p = 0.015$).
   - **Interleaved 40-Hz Wave Lag:** Periodic lag across 16 matched calf-profile pairs increases by **`+36.81 ± 21.32 ms`** under standing load (`101.75 ms -> 138.56 ms` pooled; per-leg `FL: 101.25 -> 125.25 ms`, `FR: 98.50 -> 122.75 ms`, `BL: 98.75 -> 133.25 ms`, `BR: 108.50 -> 173.00 ms`). Unloaded 1-sample (`50 ms`) shift reduces nominal `q1` MAE by >50% across all four calves (`FL: 1.815° -> 0.846°`, `FR: 1.704° -> 0.672°`, `BL: 1.697° -> 0.752°`, `BR: 2.056° -> 0.947°`), whereas standing-load MAE rises substantially under load (`FR: 3.88°`, `BR: 3.94°` nominal `q1`).

3. **Counterbalanced 8-Trial ABBA Runway Validation ([`data/mitigation_suite/runway_abba/`](data/mitigation_suite/runway_abba/), [`scripts/mitigation/run_trial_on_robot.sh`](scripts/mitigation/run_trial_on_robot.sh), [`scripts/mitigation/analyze_runway_abba.py`](scripts/mitigation/analyze_runway_abba.py) $\to$ [`data/mitigation_suite/runway_abba_summary.json`](data/mitigation_suite/runway_abba_summary.json)):**
   - Counterbalanced **Arm 3 vs. Arm 4** across all 4 seeds (`42, 101, 2026, 31415`; 20.0 s / 400 steps, steady-state steps 61–400) using `observer_use_post_clamp=True`, unclipped rear swing bounds (`BR [345, 536]`, `BL [464, 620]`), `trot_duty_factor=0.60`, and zeroed yaw trims/gains (`yaw_trim=0.0`, `k_yaw_heading=0.0`, `k_yaw_rate=0.0`).
   - Start voltages were balanced (`12.137 ± 0.065 V` Arm 3 vs. `12.097 ± 0.077 V` Arm 4, paired $p = 0.566$). Rear calf pinning dropped from **83.7%–85.8%** to **55.96%–56.62%** (matching front **53.89%–55.51%**), rear post-clamp FK $z$-excursion recovered to **2.55–2.63 cm**, and observer-vs.-post-clamp MAE dropped to **1.14°–1.24°** (Arm 3) and **2.35°–2.52°** (Arm 4).

   | Metric (Steps 61–400, $N=4$ Seeds) | Arm 3 (`nominal_1st_order`) | Arm 4 (`calibrated_2nd_order`) | Δ (%) | Paired $p$ |
   |:---|:---:|:---:|:---:|:---:|
   | **Action Rate $\|\Delta a\|$** | $0.718 \pm 0.129$ | $0.672 \pm 0.132$ | $-6.42\%$ | $0.569$ |
   | **All-12 $\|\Delta\mathrm{PWM}\|$ (PWM/step)** | $5.502 \pm 0.401$ | $5.760 \pm 0.460$ | $+4.70\%$ | $0.442$ |
   | **Roll RMS ($^\circ$)** | $6.888 \pm 0.442$ | $6.845 \pm 0.675$ | $-0.63\%$ | $0.920$ |
   | **Pitch RMS ($^\circ$)** | $12.359 \pm 0.743$ | $12.068 \pm 1.475$ | $-2.35\%$ | $0.772$ |
   | **$\|\text{Net Yaw}\|$ ($^\circ$)** | $16.18 \pm 6.52$ | $26.60 \pm 31.97$ | $+64.4\%$ | $0.617$ |

### PMTG Bounds (Absolute Amplitude Control)

The Phase-Modulated Trajectory Generator (PMTG) uses absolute amplitude scaling to ensure the RL network's outputs map safely to physical limits. Both Isaac Lab (`rospug_env_cfg.py`) and the hardware node (`pug_rl_node.py`) strictly enforce these bounds:

| Joint | Amplitude Min | Amplitude Max | Notes |
|---|---|---|---|
| **Hip** | 0.0 rad | **0.20 rad** | Replaces old `HIP_DELTA_SCALE` (`tanh`-bounded `[-0.20, +0.20]`); `pmtg_hip_command_limit = 0.15 rad`. |
| **Thigh** | **0.06 rad** | **0.35 rad** | Reverted from -0.175 to prevent backward marching. |
| **Calf** | **0.38 rad** | **0.46 (F) / 0.75 (R) rad** | Asymmetric policy envelope (`PMTG_CALF_AMP_MIN = 0.38`); clipped by swing/stance control limits (`0.30` F / `0.50` R sim, `0.28` R HW) and calibrated per-leg safe limits. |
| **Thigh Offset** | 0.0 rad | **0.20 rad** | Dynamic center-of-mass fore-aft shift (paired with HW trims `front=-0.10`, `rear=-0.16 rad`). |

The calibrated training calf command ranges (relative to each neutral, measured from the cubic PWM/angle fits and physical end-stops with a 30-PWM margin) are LF `[-0.5960, +0.4583]`, RF `[-0.7847, +0.6002]`, LB `[-0.4408, +0.5199]`, and RB `[-0.5401, +0.6100]` rad. These are actuator safety limits, not preferred gait amplitudes.

### Active Deployment Calf PWM Bounds & Asymmetric Shaping (`v185–v192`)

`pug_rl_node.py` enforces parameterized stance bounds around the `stand.d6a` calf neutrals (`CALF_NEUTRAL_RIGHT_PWM = 524.0`, `CALF_NEUTRAL_LEFT_PWM = 476.0`) via `~calf_stance_pwm_margin` (default **`12.0` PWM** $\to$ `[464..536]`) plus `_BUF = 30` PWM mechanical end-stop margins:

| Servo | Active PWM Envelope | Directional Meaning & Shaping |
|---|---|---|
| **FR calf, ID 3** | **340–536** | Lower PWM lifts (`calf_swing_limit_front=0.30`); stance grounded at `524 + 12 = 536 PWM`. |
| **FL calf, ID 6** | **464–660** | Higher PWM lifts (`calf_swing_limit_front=0.30`); stance grounded at `476 - 12 = 464 PWM`. |
| **BR calf, ID 9** | **345–536** | Swing attenuated by `calf_scale_rear=0.72`, `calf_swing_limit_rear=0.28`; stance grounded at `536 PWM`. |
| **BL calf, ID 12** | **464–620** | Swing attenuated by `calf_scale_rear=0.72`, `calf_swing_limit_rear=0.28`; stance grounded at `464 PWM`. |

On physical hardware (`v192/trial108`), all four calves track uniformly around `520 / 480 PWM` (`[472..536]` R, `[464..530]` L) without bottoming out or lifting the nose.

### Dynamic Trot Cadence, Duty Factor & Yaw Stabilization (`v192`)

To prevent diagonal swing tipping and servo interpolation lag at 20 Hz, `pug_rl_node.py` and `pug_rl_hw.launch` persist:
* `~trot_period_s`: Nominal stride duration **`1.25 s`** (`0.80 Hz`, matching Isaac Lab `cpg.py`).
* `~trot_duty_factor`: **`0.66`** (increased stance overlap from `0.60` to prevent 2-leg roll oscillations under HW servo lag, cutting Roll std from `8.07°` in `v185` to `2.75°` in `v192`).
* `~cpg_omega_scale`: Multiplicative frequency scale (default `1.0`, range `[0.10, 3.0]`).
* **Servo Move Duration:** `bus_servo_set_position(min(0.015, self._dt), cmd_list)` (`15 ms` instead of `55 ms`, removing mid-step trajectory damping).
* `~k_roll`: Proportional roll compensation gain (default `0.35`, aligned with sim `pmtg_roll_comp_gain=0.35`).
* **Yaw Stabilization:** Feedforward `~yaw_trim` (launch default **`-0.0775`** in `pug_rl_hw.launch` / `pug_highlevel_nav.launch`; `pug_rl_node.py` fallback `-0.07`, which verified `v192/trial108`) + closed-loop heading-hold (`~k_yaw_heading = 0.80` in `pug_rl_hw.launch`, `0.0` in `pug_highlevel_nav.launch`) + `0.45 s`-LPF gyro-Z rate damping (`~k_yaw_rate = 0.40` in `pug_rl_hw.launch`, `0.30` in `pug_highlevel_nav.launch`) relative to stand-up yaw (`_yaw_target_rad`) using startup residual Z-gyro bias (`_imu_gyro_z_bias`).
* **Post-Clamp Observer Feedback & Neutral Engagement:** `~observer_use_post_clamp = True` (default in `pug_rl_node.py`) feeds `_pwm_to_ctrl_angles(pwm_arr)` back into the software actuator observer, and startup engages torque directly at `stand.d6a` neutral via `bus_servo_set_position(1.0, self._neutral_stand_cmd_list())`.

### Physical Servo Mapping & IMU Frame Convention (`v185+`)
**Sign convention:** Do not copy sign constants blindly between simulation and hardware. Isaac applies mirrored `THIGH_SIGN` and `CALF_SIGN` values in joint-local coordinates. Deployment uses a shared hardware-semantic thigh command (positive means forward); left/right thigh PWM polarity is converted in `_action_to_pwm()`. For calves, deployment uses positive CPG command signs and the per-leg cubic calibration to represent each servo/linkage's direction and nonlinear response.

**IMU XY Frame & Units:** `pug_rl_node.py` converts direct SDK accelerometer readings (`g -> m/s²`) and gyro readings (`deg/s -> rad/s`), then applies **`_raw_imu_xy_to_ros(x, y) -> (-y, x)`** (`+90° CCW` rotation around Z, verified on hardware: raw `+X = Left (+Y_ros)`, raw `+Y = Backward (-X_ros)`) alongside rotated `IMU_GYRO_BIAS = [-0.0015, 0.0147, -0.0013]` and `IMU_ACCEL_BIAS = [-0.730, 0.081, 0.000]` plus startup `_imu_gyro_z_bias` subtraction.
## Quick Start — Training (Isaac Lab / rospug)

> **Active Training Dependency:** Training environments, PPO configurations, and simulation tasks live in the companion Isaac Lab repository:
> - **Repository:** [`https://github.com/ChaitanyaParate/rospug_isaac_lab.git`](https://github.com/ChaitanyaParate/rospug_isaac_lab.git) (Upstream: `https://github.com/kumar2026/ROSPug_RL.git`)
> - **Branch:** `isaac-lab-setup` | **Tested Commit:** `a7bdd6e`
> - **Local Path:** `~/rospug` (automatically resolved by `scripts/isaac_phase2/run_phase2_queue.py` and `scripts/isaac_phase2/play_phase2.py`, or override via `--rospug_root`)
> 
> Legacy MuJoCo scripts (`pug_rl/train_ppo.py`, `pug_rl/train_lstm.py`) are kept in `pug_rl/` for archival reference only.

```bash
# Activate Isaac Lab venv
source ~/isaacsim-env/bin/activate
cd ~/rospug

# Train from scratch (Run 36+ style)
python scripts/rsl_rl/train.py --task Template-Rospug-Direct-v0 --headless

# Resume from a specific checkpoint
python scripts/rsl_rl/train.py --task Template-Rospug-Direct-v0 --headless \
    --load_run 2026-09-08_10-50-53 --checkpoint model_4000.pt

# Play / visualise a checkpoint
python scripts/rsl_rl/play.py --task Template-Rospug-Direct-v0 \
    --load_run 2026-09-08_10-50-53 --checkpoint model_4000.pt

# Export policy to ONNX (done automatically by play.py → logs/.../exported/)
# Then copy to the robot deployment folder:
cp logs/rsl_rl/rospug_cpg_rl/2026-09-08_10-50-53/exported/policy.onnx \
   ~/rospug-cpg-rl/src/pug_bringup/scripts/exported/
cp logs/rsl_rl/rospug_cpg_rl/2026-09-08_10-50-53/exported/policy.onnx.data \
   ~/rospug-cpg-rl/src/pug_bringup/scripts/exported/
cp logs/rsl_rl/rospug_cpg_rl/2026-09-08_10-50-53/exported/policy.pt \
   ~/rospug-cpg-rl/src/pug_bringup/scripts/exported/

# Train VE from scratch:
# python3 ve_data_training/train_ve.py
# Resume VE training from ve_best.pt:
# python3 ve_data_training/train_ve.py --resume

# Export VE to ONNX (one-time, already done for v70 — re-run if VE is retrained):
# Requires: source ~/isaacsim-env/bin/activate
# python3 ve_data_training/export_ve_onnx.py
# This generates ve_best_scripted.onnx from ve_best_scripted.pt.
# Copy to Jetson:
# scp src/pug_bringup/scripts/exported/ve_best_scripted.onnx \
#     hiwonder@<jetson-ip>:/home/hiwonder/pug/src/pug_bringup/scripts/exported/

# Exported actor ONNX embeds EmpiricalNormalization. Deployment passes raw
# observations directly; do not apply obs_stats.npz a second time.

# Launch TensorBoard
tensorboard --logdir logs/rsl_rl --host 0.0.0.0 --port 6006
```

**Training key config files:**

| File | Purpose |
|---|---|
| `source/rospug/rospug/tasks/direct/rospug/rospug_env.py` | Environment, CPG, rewards, observations |
| `source/rospug/rospug/robots/cpg.py` | CPG amplitudes, signs, scales |
| `source/rospug/rospug/tasks/direct/rospug/agents/rsl_rl_ppo_cfg.py` | PPO hyperparameters |


## Quick Start — Deployment / ROS (Gazebo Simulation)

> **Note:** Active deployment no longer uses Docker. The ROS node runs natively on the Jetson Nano under ROS Melodic. Gazebo simulation is available for local testing.

```bash
# (On development machine with ROS Melodic + catkin workspace built)
cd ~/rospug-cpg-rl
source devel/setup.bash

# Run the RL policy in Gazebo simulation (open-loop CPG test)
roslaunch pug_bringup pug_rl_hw.launch open_loop:=true sim:=true

# Run RL closed-loop in simulation
roslaunch pug_bringup pug_rl_hw.launch sim:=true
```

<details>
<summary>▶ Legacy: Docker-based Gazebo simulation (MuJoCo/SB3 era)</summary>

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

# Run the RL policy in Gazebo simulation (old SB3 .zip model)
~/rl_venv/bin/python src/pug_bringup/scripts/pug_rl_node.py \
    _model_path:=best_model.zip _recurrent:=true _sim:=true
```
</details>

---

## Quick Start — Isaac Sim Export

If you intend to train or deploy in NVIDIA Isaac Sim, a standalone, physics-calibrated URDF is required. We provide a zero-dependency Python script to convert the ROS Xacro files into an Isaac Sim-ready asset folder.

```bash
# Generate the Isaac Sim assets (no ROS installation required)

# Copy the meshes into the asset folder
mkdir -p isaac_sim_assets/meshes
cp -r src/pug_description/meshes/* isaac_sim_assets/meshes/
```

**Import Notes:**
- Import `isaac_sim_assets/pug.urdf` via File → Import → URDF.
- Uncheck **Fix Base Link** (the quadruped must be free-floating).
- Set joint drive type to **Position**.
- The script automatically injects the correct ground-truth physics (1.65 kg base mass, 2.94 Nm stall torque, 0.8 damping) based on `hw_characterisation.json`. However, you must manually set the **Actuator low-pass filter (τ = 0.029 s)** in the USD properties after import.

---

## Quick Start — Physical Hardware Deployment (Jetson Nano)

Connect to the robot over WiFi (`HW*`, pw: `hiwonder`) and SSH in.

```bash
# ── On the Jetson Nano ─────────────────────────────────────────

# 1. Stop the background auto-start service (locks the serial port otherwise)
sudo systemctl stop pug_bringup.service
sudo systemctl disable pug_bringup.service    # prevent it restarting on reboot

# 2. Kill any stale ROS processes
sudo killall -9 rosmaster roslaunch python python3

# 3. Start ROS master (in a separate terminal or screen session)
roscore &

# 4. Launch the RL node (current launch defaults: trot_period_s=1.25, trot_duty_factor=0.66, yaw_trim=-0.0775, k_yaw_heading=0.80, k_yaw_rate=0.40)
roslaunch pug_bringup pug_rl_hw.launch

# ── Stage 2B: Autonomous High-Level Navigation + LiDAR Obstacle Avoidance ──
# Neural 4 Hz navigator + 10 Hz safety reflexes (Oradar MS200 3.5m LiDAR):
roslaunch pug_bringup pug_highlevel_nav.launch mode:=neural

# Classical reactive avoidance + PID heading lock:
roslaunch pug_bringup pug_highlevel_nav.launch mode:=classical

# ── Wi-Fi Offloaded 2D SLAM & Navigation (Jetson <-> Laptop ROS 2 Jazzy) ──
# 1. On Jetson Nano (12 m LiDAR + Stage 1 CPG-RL + UDP bridge w/ Stage 2B RL fallback):
roslaunch pug_bringup pug_hw_wifi_offload.launch laptop_ip:=192.168.149.98

# 2. On Laptop: launch live SLAM + RViz2 (defaults to mode:=teleop enable_slam:=true):
bash /home/chaitanya/rospug-cpg-rl/laptop_nav/run_hw_offload.sh

# 3. On Laptop (2nd terminal): hold-to-move deadman keyboard teleop, then save map:
bash /home/chaitanya/rospug-cpg-rl/laptop_nav/run_teleop.sh
ros2 run nav2_map_server map_saver_cli -f /home/chaitanya/rospug-cpg-rl/laptop_nav/maps/room_map

# 4. On Laptop: autonomous navigation on saved map (AMCL + Global A*, mode:=classical|neural):
bash /home/chaitanya/rospug-cpg-rl/laptop_nav/run_hw_offload.sh enable_slam:=false enable_localization:=true mode:=classical
# (Full checklist & overrides in laptop_nav/README.md)

# ── Dynamic Omnidirectional Keyboard Teleoperation (Stage 1) ───
# Launch dynamic mode on the Jetson Nano (subscribes to /cmd_vel with watchdog):
roslaunch pug_bringup pug_rl_hw.launch use_dynamic_cmd_vel:=true

# In a second terminal on workstation or Jetson, launch keyboard teleop:
# Note: _repeat_rate:=10.0 streams continuous commands at 10 Hz to prevent watchdog starvation
rosrun teleop_twist_keyboard teleop_twist_keyboard.py _speed:=0.20 _turn:=0.45 _repeat_rate:=10.0

# ── Common overrides ─────────────────────────────────────────
# Feedforward yaw trim & closed-loop yaw gains (current launch defaults: -0.0775 / 0.80 / 0.40; v192 verified at -0.07):
roslaunch pug_bringup pug_rl_hw.launch yaw_trim:=-0.0775 k_yaw_heading:=0.80 k_yaw_rate:=0.40

# Supervised safety test with fall recovery gate enabled:
roslaunch pug_bringup pug_rl_hw.launch enable_recovery_gate:=true

# Open-loop CPG only (no RL, safe for testing servo motion):
roslaunch pug_bringup pug_rl_hw.launch open_loop:=true

# Custom forward velocity (default 0.2 m/s):
roslaunch pug_bringup pug_rl_hw.launch cmd_vx:=0.15

# Custom policy path:
roslaunch pug_bringup pug_rl_hw.launch model_path:=/abs/path/to/policy.onnx

# Custom VE path (default points to ve_best_scripted.onnx):
roslaunch pug_bringup pug_rl_hw.launch ve_model_path:=/abs/path/to/ve_best_scripted.onnx

# Custom trot cadence / duty factor (verified defaults: 1.25s, 0.66):
roslaunch pug_bringup pug_rl_hw.launch trot_period_s:=1.25 trot_duty_factor:=0.66

# Dynamic frequency scale multiplier (e.g. 1.25x faster stepping):
roslaunch pug_bringup pug_rl_hw.launch cpg_omega_scale:=1.25

# ── Telemetry logs are saved to: ───────────────────────────────
ls ~/pug_rl_logs/*.jsonl
```

<details>
<summary>▶ Legacy: Direct Python invocation (before pug_rl_hw.launch existed)</summary>

```bash
# Install Python 3.8 venv dependencies (one-time setup)
~/rl_venv/bin/pip install --trusted-host pypi.org --trusted-host pypi.python.org \
    --trusted-host files.pythonhosted.org netifaces numpy scipy stable-baselines3 sb3-contrib

# Start the minimal hardware drivers separately (old flow required this)
roslaunch pug_bringup driver.launch
```

</details>

---

## Hardware Tuning (Physical Sim-to-Real ROS Parameters)

All hardware CPG shaping, attitude stabilization, and yaw calibration parameters are exposed via `pug_rl_hw.launch`, `pug_highlevel_nav.launch`, and `pug_rl_node.py` (no hardcoded constant patching or retraining required):

```xml
<!-- Current Launch Defaults (pug_rl_hw.launch; v192/trial108 verified at yaw_trim=-0.07) -->
<arg name="trot_period_s"           default="1.25"/>
<arg name="trot_duty_factor"        default="0.66"/>
<arg name="calf_scale_front"        default="1.00"/>
<arg name="calf_scale_rear"         default="0.72"/>
<arg name="calf_swing_limit_front"  default="0.30"/>
<arg name="calf_swing_limit_rear"   default="0.28"/>
<arg name="calf_stance_pwm_margin"  default="12.0"/>   <!-- 536 R / 464 L around 524/476 -->
<arg name="thigh_offset_trim_front" default="-0.10"/>  <!-- negative pulls thighs rearward -->
<arg name="thigh_offset_trim_rear"  default="-0.16"/>
<arg name="k_roll"                  default="0.35"/>
<arg name="yaw_trim"                default="-0.0775"/> <!-- pug_rl_node.py fallback: -0.07 -->
<arg name="k_yaw_heading"           default="0.80"/>    <!-- 0.0 in pug_highlevel_nav.launch -->
<arg name="k_yaw_rate"              default="0.40"/>    <!-- 0.30 in pug_highlevel_nav.launch -->
<arg name="observer_type"           default="nominal_1st_order"/> <!-- or calibrated_2nd_order -->
```
> `pug_rl_node.py` also defaults `~observer_use_post_clamp` to `True` so the software observer tracks post-clamp dispatched PWM angles (`_pwm_to_ctrl_angles()`).

---

## Repository Structure

```
rospug-cpg-rl/                           # ← This repo (ROS deployment)
├── README.md                            # This file
├── MATHEMATICS.md                       # Complete mathematical spec (CPG, PMTG, 4-bar LUTs, observers)
├── PRE_RUN_CHECKLIST.md                 # Pre-flight readiness & observer reconciliation audit
├── COMMANDS.md                          # Quick reference command cheatsheet
├── data/                                # Structured RSS 2027 hardware benchmark & calibration datasets
│   ├── from_robot_raw/                  # 36-trial multi-seed factorial runway logs (Arms 1, 3, 4)
│   ├── step0_duration_sweep/            # Initial 4-calf Step-0 duration sweep (160 files)
│   ├── step0_duration_sweep_all12/      # 480 Step-0 physical step-response trials (all 12 servos)
│   ├── mitigation_suite/                # Matched-voltage in_air/standing suite + 8-trial ABBA runway
│   ├── archive_pilots/                  # Early Step-0 pilot traces (`step0_test/`, `test_step0/`)
│   └── actuator_calibration/            # Servo characterisation dataset + `final_dataset/actuator_dataset_merged.json`
├── DATA/                                # Curated paper dataset index (`01_..08_`, `MISSING_DATA.md`)
├── scripts/                             # Hardware benchmark, observer ID, mitigation, paper, & deploy scripts
│   ├── benchmarks/                      # H1–H3 automated validation, optical test, & statistical suites
│   ├── mitigation/                      # Matched-voltage load suite, 3-cycle backlash, & ABBA runner/analyzer
│   ├── calibration/                     # Bench characterisation & servo calibration tools + JSON snapshots
│   ├── paper/                           # Telemetry audit, publication figures, Step-0 & data organizers
│   ├── isaac_phase2/                    # Isaac Lab Phase 2 training queue & replay helpers
│   ├── deploy/                          # Robot SSH sync & trial deployment helpers (`sync_to_robot.sh`, `deploy_and_run_trial.sh`)
│   ├── h1_benchmark/                    # Frozen 44-run hardware calf benchmark JSONLs
│   ├── h1_sim_benchmarks/               # Matched 44-run Isaac Lab simulation benchmark JSONLs
│   └── results/                         # Frozen JSON/plot outputs (`h1/`, `h2/`, `h3/`, `optical/`, `paper_telemetry_audit.json`)
├── isaac_sim_assets/                    # Isaac Sim-ready URDF + meshes
│   └── pug.urdf
├── hardware_run_log/                    # Per-run telemetry logs and analysis (JSONL, v3 to v192)
│   ├── README.md                        # Master hardware log index — see here for full history & metrics
│   ├── v49/  ← First clean RL walk (Run 36 anti-spin policy)
│   ├── v60/  ← First PMTG 16-dim run (zero circling, excellent thigh symmetry)
│   ├── v69/  ← 66.9s run, pre-VE baseline
│   ├── v70/  ← 88.5s sustained trot (historic pre-kinematics-overhaul peak)
│   ├── v154_arm2_seed_101_arm1/ .. v158_dynamic_key/   # Phase 2 H3 pilots + Stage 1 omni yaw trim
│   ├── v159_dynamic_keys_full/ .. v182/                # Stage 2B high-level nav & cadence/calf sweeps
│   └── v183/ .. v192_verified_30s_yaw_trim_0.07/       # Rear-swing retrain, IMU fix & 30s yaw-stabilized runs
├── docs/                                # Active contracts, assets & archived documentation
│   ├── ARTIFACT_CONTRACT.md             # ONNX input/output contract
│   ├── assets/                          # Architecture & limit diagrams (`pug_archetecture.png`, `*_limit.png`)
│   └── legacy/                          # Archived `LEGACY_TRAINING.md`, `LEGACY_DEPLOYMENT.md`, `.docx`, & `docker/`
├── papers/                              # Deduplicated local reference PDFs
├── ve_data_training/                    # Velocity estimator training & ONNX export (`export_ve_onnx.py`)
├── laptop_nav/                          # Offloaded Laptop ROS 2 Jazzy 2D SLAM & Navigation suite
│   ├── README.md                        # Wi-Fi offload setup & 4-stage hardware bringup checklist
│   ├── wifi_bridge_laptop.py            # Binary UDP <-> ROS 2 bridge, scan unwrap, ZUPT odom & TF
│   ├── teleop_hold.py                   # Hold-to-move deadman keyboard teleop (Tk + terminal fallback)
│   ├── run_hw_offload.sh                # One-command ROS 2 Jazzy offload launcher
│   ├── run_teleop.sh                    # One-command deadman teleop launcher
│   ├── launch/hw_offload.launch.py      # Launches bridge, laser_filters, slam_toolbox/AMCL, nav, RViz2
│   ├── config/                          # `slam_toolbox_hw.yaml`, `amcl_hw.yaml`, `rospug_hw_params.yaml`
│   └── maps/                            # Saved occupancy maps (`map_saver_cli` output)
├── pug_rl/                              # ⚠️ LEGACY MuJoCo/SB3 RL stack — ARCHIVED, not active
│   ├── models/pug_scene.xml            # MuJoCo scene (legacy)
│   ├── pug_env.py                      # Legacy Gymnasium env (9-dim action, MuJoCo)
│   ├── train_ppo.py                    # Legacy MLP-PPO (Stable-Baselines3) — ARCHIVED
│   ├── train_lstm.py                   # Legacy RecurrentPPO LSTM (sb3-contrib) — ARCHIVED
│   ├── eval_policy.py                  # Legacy policy evaluator — ARCHIVED
│   └── runs/                           # Legacy SB3 checkpoints (.zip + vecnormalize.pkl)
└── src/                                # ROS Melodic catkin workspace (base packages cloned from Hiwonder/ROSpug)
    ├── pug_bringup/
    │   ├── config/
    │   │   └── laser_filter_slam.yaml   # 12.0 m SLAM LiDAR filter (rear chassis mask + full room range)
    │   ├── launch/
    │   │   ├── pug_rl_hw.launch         # ← PRIMARY LAUNCH FILE for hardware RL runs
    │   │   ├── pug_highlevel_nav.launch # ← Stage 2B LiDAR autonomous navigation launch
    │   │   ├── pug_hw_wifi_offload.launch # ← Wi-Fi offloaded SLAM/Nav Jetson-side launch
    │   │   └── driver.launch            # Hardware driver (servos + IMU only)
    │   └── scripts/
    │       ├── pug_rl_node.py           # ← MAIN DEPLOYMENT NODE (Isaac Lab ONNX policy, 20 Hz)
    │       ├── visualize_gaits.py       # Sibling Hopf CPG generator & gait visualiser
    │       ├── pug_highlevel_controller.py # ← Stage 2B / 2A high-level LiDAR navigator (4 Hz neural / 10 Hz reflex)
    │       ├── pug_wifi_bridge_robot.py # Thin binary UDP bridge + Stage 2B RL disconnect/avoidance fallback
    │       ├── exported/                # Deployed model artefacts (`policy.onnx`, `highlevel_nav_policy.onnx`, `ve_best_scripted.onnx`)
    │       └── exported_high_level_control/ # Standalone Stage 2B high-level ONNX artifacts
    ├── pug_description/                # URDF + meshes (upstream Hiwonder/ROSpug)
    └── pug_driver/
        └── ros_robot_controller/       # Hiwonder hardware SDK + ROS bridge (upstream Hiwonder/ROSpug)
```

> **Upstream ROS packages ([`src/`](src/)):** Cloned from [Hiwonder/ROSpug](https://github.com/Hiwonder/ROSpug) (`pug_description`, `pug_driver`, `pug_peripherals`, `pug_navigation`, `pug_slam`, `pug_app`, `pug_example`, `pug_tutorial`, `lab_config`, and base `pug_bringup`), with custom modifications tracked on top:
> - **Added in `src/`:** `pug_bringup/config/laser_filter_slam.yaml`, `pug_bringup/launch/{pug_rl_hw.launch,pug_highlevel_nav.launch,pug_hw_wifi_offload.launch}`, `pug_bringup/scripts/{pug_rl_node.py,visualize_gaits.py,pug_highlevel_controller.py,pug_wifi_bridge_robot.py,exported/,exported_high_level_control/}`, and `pug_description/{launch/gazebo_rl.launch,launch/gazebo_tune.launch,worlds/zero_gravity.world}`.
> - **Edited in `src/`:** `pug_bringup/{CMakeLists.txt,package.xml}`, `pug_description/{urdf/pug.urdf.xacro,urdf/pug.gazebo.xacro,config/gazebo_control.yaml}`, `pug_driver/pug_control/scripts/pug_node.py`, and `pug_tutorial/scripts/base_control_course/demo01_trot_gait.py` (with `pug_peripherals/launch/oled_display.launch` removed).
> **Active training repo:** `~/rospug` (Isaac Lab extension, separate from this repo).  
> See the [Quick Start — Training](#quick-start--training-isaac-lab--rospug) section above for the current workflow.


---

## Hardware

| Component | Spec |
|---|---|
| Robot | Hiwonder ROSpug (12-DOF quadruped, 1.65 kg) |
| Servos | 12× HTS-30HS Serial Bus — **30 kg·cm / 2.94 N·m stall @ 12V**, 10.47 rad/s no-load, 0–240° / 1000 units |
| Power | 11.1V 3S LiPo (9.6V min – 12.6V max); measured sag ~50–170 mV under 12-servo hold |
| Onboard compute | Jetson Nano, Ubuntu 18.04, ROS Melodic |
| Perception | MS200 pulsed TOF Lidar (13.4m max range, 0.1m min, 7–15 Hz) |
| Dev machine | Lenovo LOQ, RTX 5050 (8 GB VRAM), CUDA 12.6 |

---

## Hardware Characterisation — Key Measured Parameters

> Full dataset (Source): `DATA/01_actuator_characterisation/hw_characterisation_all_tests.json`  
> Full reference: `pug_rl/HW_CHARACTERISATION_README.md`  
> Measurements in `hw_characterisation_all_tests.json` are **unloaded (robot suspended)**; matched-voltage **standing-load (`on_ground_standing`) vs. unloaded (`in_air`)** characterization is now recorded in [`data/mitigation_suite/`](data/mitigation_suite/matched_voltage_summary.json).

### Communications & Timing

| Metric | Value | RL Impact |
|--------|-------|-----------|
| **Sequential Read Latency (ROS driver)** | **20.1 ms / servo** (~241 ms for 12 servos) | Conflates software framing and reply-parsing; makes sequential polling impractical within 50-ms budget under Python driver |
| **Step 0 Single-Servo Host Logging Rate** | **~500 Hz** (2 ms log interval) | Host-side logging loop rate; fresh register update frequency at servo hardware not separately timestamped |
| **Motion Onset Dead Time ($t_\text{onset}$)** | **38.8–47.4 ms** (mean 45.7 ms at $D=50$ ms) | Cleanest physical motion dead time before initial potentiometer deflection |
| **50% Rise Time ($t_{50\%}(D)$)** | **$58.95\text{ ms} + 0.350 \cdot D$** ($R^2 = 0.454$) | Base intercept uniform across joint groups to within $\pm 1.2$ ms; duration-proportional slope $\alpha = 0.350$ |
| **90% Settling Time ($D=50\text{ ms}$)** | **$107.5 \pm 16.9\text{ ms}$** | Closed-loop commands settle over exactly two 20-Hz control steps |
| Command write rate (100 Hz, 12 servos) | ✅ **100.0 Hz** achieved | Policy can command at 100 Hz |
| **Actual Closed-Loop Rate** | **~20–25 Hz** | MLP + telemetry drops rate to ~40–50ms step gaps |
| Max RTT spike | 40.4 ms | Include in latency buffer; not a typical value |

> ⚠️ **SDK Timing Bug (Fixed):** The Hiwonder SDK's `bus_servo_set_position` expects duration in **seconds** (it multiplies by 1000 internally). Passing millisecond values (e.g. 33) caused the STM32 to block the serial bus for 33 seconds, leading to immediate `STALE READ!` timeouts when trying to query servo positions. This was corrected in both `collect_actuator_data.py` and `pug_rl_node.py`.
>
> ⚠️ **Systemic Timing Gaps (v86 Issue):** Real-world runs show frequent control loop blocking, with gaps >50ms in ~8% of steps (worst case >330ms). At native CPG frequencies (1.25 Hz), a 330ms gap advances the open-loop CPG phase by >150°, causing violent leg snaps when control resumes. A fix clamping CPG phase advance on gaps >2×DT_CTRL is required for stable locomotion.
>
> ✅ **TX/RX Race Fixed:** A further bug caused the background reader thread's `buf_write` (read request) to collide on the serial port with the main loop's `buf_write` (position command), corrupting STM32 replies. Fixed by stopping the background reader before the sweep and reading the target servo **synchronously** after each write (`write → sleep(5ms) → read`).
>
> ✅ **Initial Positions Validated:** The data collector now correctly samples the resting physical angles before enabling torque. The measured physical neutral offsets (approx. `±24°` for hips, `±0.4°` for thighs, and `±6°` for calves) match the expected CAD assembly offsets and provide a stable zero-point for motion.

### Actuator Dynamics (Unloaded)

| Metric | Hip | Thigh | Calf |
|--------|-----|-------|------|
| **-3 dB bandwidth (Bode)** | **5.5 Hz** | **5.5 Hz** | **5.5 Hz** |
| Step rise time (large signal) | 79.4 ms | 119.8 ms | 80.2 ms |
| Step settling time (2%) | 255.7 ms | 233.1 ms | 271.1 ms |
| Internal Servo Backlash | 0.00419 rad | 0.00168 rad | 0.00147 rad |
| External Output Play | N/A | N/A | **0.052–0.087 rad (3–5°)** |
| Global MAE (Cubic Fits) | N/A (Linear) | N/A (Linear) | **0.0157 rad (0.90°)** |

> ⚠️ **Loaded Tracking Lag (v86 Issue):** Under load, cross-correlation shows physical servo tracking lags the commanded position by **~7 control steps (350ms)**. At the native 1.25 Hz CPG frequency (800ms cycle), the servo lag equals 44% of the cycle, meaning physical legs are moving completely out of phase with the CPG. Locomotion frequencies must be scaled down (e.g. to 0.75 Hz) to allow these serial bus servos to track the trajectory.
>
> CPG commands above **1.5 Hz** accumulate >40° phase lag on the thigh. The calf has ~250× more external backlash than the hip/thigh internal backlash due to the four-bar linkage.

### Joint Configuration — Validated Hardware Reference

> ✅ All values below are validated on physical hardware (`actuator_dataset_merged_corrected_v6.json`, 2026-08-14).  
> Full reference: `data/actuator_calibration/actuator_data_collection.md` Section 1.

#### Servo ID Mapping & URDF Joint Limits

| Joint | Servo ID | URDF Min (rad) | URDF Max (rad) | URDF Min (°) | URDF Max (°) |
|---|---|---|---|---|---|
| FR_hip | 1 | -0.6 | +0.6 | -34.4° | +34.4° |
| FR_thigh | 2 | -1.2 | +1.2 | -68.8° | +68.8° |
| FR_calf | 3 | -1.5 | +1.5 | -85.9° | +85.9° |
| FL_hip | 4 | -0.6 | +0.6 | -34.4° | +34.4° |
| FL_thigh | 5 | -1.2 | +1.2 | -68.8° | +68.8° |
| FL_calf | 6 | -1.5 | +1.5 | -85.9° | +85.9° |
| BR_hip | 7 | -0.6 | +0.6 | -34.4° | +34.4° |
| BR_thigh | 8 | -1.2 | +1.2 | -68.8° | +68.8° |
| BR_calf | 9 | -1.5 | +1.5 | -85.9° | +85.9° |
| BL_hip | 10 | -0.6 | +0.6 | -34.4° | +34.4° |
| BL_thigh | 11 | -1.2 | +1.2 | -68.8° | +68.8° |
| BL_calf | 12 | -1.5 | +1.5 | -85.9° | +85.9° |

#### Validated Neutral (Stable Stand) Rest Positions

Measured with torque **off**, robot on flat ground. These are the physical mechanical zeros.

| Joint | Rest Position (rad) | Rest Position (°) |
|---|---|---|
| FR_hip | **-0.4147** | -23.8° |
| FR_thigh | **+0.0063** | +0.4° |
| FR_calf | **-0.1005** | -5.8° |
| FL_hip | **+0.4147** | +23.8° |
| FL_thigh | **-0.0063** | -0.4° |
| FL_calf | **-0.1047** | -6.0° |
| BR_hip | **-0.4231** | -24.2° |
| BR_thigh | **+0.0063** | +0.4° |
| BR_calf | **+0.1047** | +6.0° |
| BL_hip | **+0.4273** | +24.5° |
| BL_thigh | **-0.0063** | -0.4° |
| BL_calf | **+0.1005** | +5.8° |

> **⚠️ CRITICAL:** Do **NOT** apply these offsets in Isaac Lab! The simulated URDF has perfect geometry where `0.0` is exactly straight. These measured offsets are physical servo horn assembly misalignments unique to the real robot. You must only apply them (subtract them) in `pug_rl_node.py` on the Jetson Nano so the hardware behaves identically to the `0.0`-centered simulation.

#### PWM Kinematics Convention

The servo bus uses 0–1000 raw counts (0–240°). `RAD_TO_PWM ≈ 238.7 counts/rad`.
Following a rigorous manual re-calibration, the true physical baseline PWM values for the ideal 0-degree stance are:

| Servo IDs | Joints | Commanded Center (0 rad) | Encoder Readback (0 rad) | ctrl→PWM Direction | Physical Effect | Notes |
|---|---|---|---|---|---|---|
| 1 (FR_hip) | FR hip | **500** | **~395** | `-(ctrl)` → PWM↓ | PWM↑ moves front hips **Left** | Front hips are inverted vs back |
| 4 (FL_hip) | FL hip | **500** | **~595** | `+(ctrl)` → PWM↑ | PWM↑ moves front hips **Left** | Front hips are inverted vs back |
| 7 (BR_hip) | BR hip | **500** | **~597** | `+(ctrl)` → PWM↑ | PWM↑ moves back hips **Right** | |
| 10 (BL_hip) | BL hip | **500** | **~408** | `-(ctrl)` → PWM↓ | PWM↑ moves back hips **Right** | |


> ⚠️ **Critical Physical Ground Truth:**
> - `ID 1 (FR_hip)`: PWM < 500 = Out, PWM > 500 = In
> - `ID 2 (FR_thigh)`: PWM < 500 (or < 300) = Back, PWM > 500 (or > 300) = Front (Forward)
> - `ID 3 (FR_calf)`: PWM < 500 = Up (away from ground), PWM > 500 = Down (toward ground)
> - `ID 4 (FL_hip)`: PWM < 500 = In, PWM > 500 = Out
> - `ID 5 (FL_thigh)`: PWM < 500 (or < 700) = Front (Forward), PWM > 500 (or > 700) = Back
> - `ID 6 (FL_calf)`: PWM < 500 = Down (toward ground), PWM > 500 = Up (away from ground)
> - `ID 7 (BR_hip)`: PWM < 500 = In, PWM > 500 = Out
> - `ID 8 (BR_thigh)`: PWM < 500 (or < 300) = Back, PWM > 500 (or > 300) = Front (Forward)
> - `ID 9 (BR_calf)`: PWM < 500 = Up (away from ground), PWM > 500 = Down (toward ground)
> - `ID 10 (BL_hip)`: PWM < 500 = Out, PWM > 500 = In
> - `ID 11 (BL_thigh)`: PWM < 500 (or < 700) = Front (Forward), PWM > 500 (or > 700) = Back
> - `ID 12 (BL_calf)`: PWM < 500 = Down (towards ground), PWM > 500 = Up (away from ground)
>
> ⚠️ **Historical Calf Clamping Limits (v130–v140, superseded — see Active Deployment Calf PWM Bounds above `[340, 536]`, `[464, 660]`, `[345, 536]`, `[464, 620]`):**
> - `ID 3 (FR_calf)`: Clamped to **[340, 520] PWM** (ground extension capped at +20 counts from neutral 500; swing lift governed by CPG `~calf_swing_limit_front=0.24 rad`).
> - `ID 6 (FL_calf)`: Clamped to **[480, 660] PWM** (ground extension capped at -20 counts from neutral 500; swing lift governed by CPG `~calf_swing_limit_front=0.24 rad`).
> - `ID 9 (BR_calf)`: Clamped to **[470, 540] PWM** (swing lift capped at -30 counts, ground extension expanded to +40 counts from neutral 500, eliminating stance saturation).
> - `ID 12 (BL_calf)`: Clamped to **[460, 530] PWM** (ground extension expanded to -40 counts from neutral 500, eliminating stance saturation; swing lift capped at +30 counts).

### IMU (Static, Flat Surface, n=249)

> **Raw Sensor-Axis Note:** Values below reflect the raw `Board.get_imu()` axes prior to ROS-frame mapping. Since `v185`, `pug_rl_node.py` applies `_raw_imu_xy_to_ros(x, y) -> (-y, x)` (`+90° CCW` rotation around Z) and subtracts rotated `IMU_GYRO_BIAS = [-0.0015, 0.0147, -0.0013]` rad/s and `IMU_ACCEL_BIAS = [-0.730, 0.081, 0.000]` m/s² plus startup `_imu_gyro_z_bias`.

| Axis | Gyro Bias (rad/s) | Gyro Noise σ | Accel Bias (m/s²) | Accel Noise σ |
|------|-------------------|--------------|--------------------|---------------|
| X (forward) | +0.0147 | 0.0040 | +0.081 | 0.076 |
| Y (lateral / roll axis) | +0.0015 | 0.0063 | +0.730 | 0.045 |
| Z (vertical) | -0.0013 | 0.0081 | +9.854 (≈ g) | 0.041 |

> ⚠️ Y-axis accel bias (+0.730 m/s²) is anomalously high — investigate before EKF integration.  
> ⚠️ ROS driver hardcodes covariance at 0.0004; measured X-axis variance is **14× larger** (0.0058).  
> ⚠️ `/ros_robot_controller/imu_raw` publishes empty quaternions (zeros). The `imu_filter` complementary filter in `driver.launch` is required to get valid orientation. The `pug_rl_node.py` contains an accelerometer-based fallback for the raw topic.

---

## Hardware Run Log Analysis

> Logs stored in: `hardware_run_log/`. **Full root-cause analyses across archived and active runs (`v3` to `v192`) are in [`hardware_run_log/README.md`](hardware_run_log/README.md).**

| Run | Steps | Duration | Hz | Key Observations |
|-----|-------|----------|----|------------------|
| `pug_rl_20230302_210227.csv` | 749 | 24s | ~31 | First successful run; roll/pitch=0 (IMU bug) |
| `pug_rl_20230302_210447.csv` | 1200 | 34s | ~35 | Vel drift to +6.9 m/s (IMU bug propagating) |
| `pug_rl_20260717_192301.csv` | 1839 | 39s | ~49 | Best run; only 0.1% spikes; IMU still zeros |
| `pug_rl_20230302_211339.jsonl` | >2000 | 45s | ~50 | **14 crash events.** Policy asymmetrical limp. |
| `pug_rl_20230302_212621.jsonl` | >1000 | ~25s | ~50 | **Violent backflip.** Ghost Actuator Bug found. |
| `hardware_run_log/v3/pug_rl_20230302_215941.jsonl` | **1057** | **57s** | 30 | **First run with corrected sign conventions + default_joint_pos fix.** No falls. Twitching/turning only — root-caused to 3 new bugs (Bugs 9–11). |
| `hardware_run_log/v4/pug_rl_20230302_210927.jsonl` | **1722** | **95s** | 30 | **Deployment test.** Frequent recovery gate activations (~0.75s cycle) & foot dragging. Root-caused to Bugs 12–15 (see below). |
| `hardware_run_log/v5/` to `v8/` | — | — | 30 | Iterative telemetry mapping fixes: aligned safety clipping indices to type-ordered bounds. |
| `hardware_run_log/v9/` | — | — | 30 | **Rear Leg Mirror Fix:** Corrected 180° back leg inverse signs; back legs now provide symmetric thrust. |
| `hardware_run_log/v10/` | — | — | 30 | Validated symmetric stride, but severe nose-dive issues persisted. |
| `hardware_run_log/v11/` | — | — | — | **Chassis Stall:** Robot nosedived causing severe loop stalls (203ms). Front thighs jammed at PWM 795 collision boundary. |
| `hardware_run_log/v12/` | — | — | 30 | **Breakthrough run:** Removed double-dipped `FRONT_THIGH_OFFSET` & fixed `alpha` gait blending math. Front leg stall resolved; healthy stride proven. |
| `hardware_run_log/v13/` | — | — | 30 | **Calf Linkage Boost:** Added 2.0x CALF_RAD_TO_PWM multiplier to overcome mechanical dragging from the four-bar linkages. |
| `hardware_run_log/v23/` to `v27/` | — | — | 30 | **Explosive Startup:** Thighs swung wildly on boot. Lowered `HW_THIGH_SCALE` from 2.8 to 0.90, added 1s IMU settle time. |
| `hardware_run_log/v28/` to `v29/` | — | — | 30 | **Neutral Stance / EMA Bug:** Standup targeted physical neutral, but RL step 1 expected Isaac Lab offset (-0.15 rad). EMA artifact caused step-1 snap. Fixed. |
| `hardware_run_log/v30/` to `v39/` | — | — | 30 | Iterative gait and telemetry testing. |
| `hardware_run_log/v40_cpg_only/` | 100+ | — | 30 | **Recovery Loop & Desync Bug Fixed:** Root-caused infinite recovery loops caused by physically snagged legs. Added state-machine resets and smoothed EMA transitions. |
| `hardware_run_log/v41_cpg_only/` | 1300+ | — | 30 | **The 500 Delta Bug:** Found catastrophic math error in desync check triggering false-positive recoveries. |
| `hardware_run_log/v42_cpg_only/` | 740+ | — | 30 | **Gyro Threshold & Node Crash:** Fixed gyro thresholds causing false recoveries, and patched NameError causing torque loss. |
| `hardware_run_log/v43_cpg_only/` | — | — | 30 | **Rear Knee Contact Discovery:** Rear knees striking ground during stance; decoupled `BACK_CALF_AMP` from swing amplitude. |
| `hardware_run_log/v44_cpg_only/` | — | — | 30 | **Stable Open-Loop Trot & Walk:** First clean open-loop runs of both gaits using all validated hardware fixes. |
| `hardware_run_log/v45_cpg_only/` | — | — | 30 | **Duty Factor Alignment:** Eliminated flight phase by raising trot duty factor to 0.65; verified in open-loop. |
| `hardware_run_log/v46/` | 648 | 32.2s | 30 | **First RL Run (Run 35 policy):** VE frame dim mismatch fixed, obs_stats.npz extracted. OOD gyro (mean 30.7 rad/s) drove hip saturation at 49.5%/50.5%. No recovery gate events. |
| `hardware_run_log/v47/` | 768 | ~37s | 30 | **Spinning Exploit Detected:** Policy locked to `(1,-1,-1,1)` hip pattern >54% of steps. Robot circled continuously. Traced to weak `rew_scale_yaw_drift=-12.0`. |
| `hardware_run_log/v48/` | 753 | 36.1s | 30 | **Scale Clamping Test:** Halved THIGH/HIP_DELTA_SCALE. Spinning slowed but exploit persisted (53.1% sat). 5 recovery events. Hardware-side fix insufficient. |
| `hardware_run_log/v49/` | 1150 | **55.1s** | 30 | **First Real RL Walk:** Run 36 anti-spin policy. Recovery gate fired **10 episodes / 193 steps (14.4%)** — triggered by bus-chatter gyro saturation (±128 rad/s), not real falls (chassis upright throughout). vx_est=0.166 m/s (83% tracking). BR_cal/BL_cal stall events remain as next bottleneck. |
| `hardware_run_log/v50/` | 994 | 47.4s | 30 | **Hardware Mitigation Test:** Run 36 policy. Recovery gate fired **8 episodes / 148 steps (13.0%)** — same bus-chatter gyro artifact as v49, no real falls. Reduced THIGH_DELTA_SCALE (0.20) and HW_CALF_SCALE (0.85). Visual issues: FL opening too much (saturation) and BR bending too much (stall). Fixes queued for v51 and retraining. |
| `hardware_run_log/v51/` | — | — | 24 | **model_4000 First Deploy:** New retrained policy (Run 42.2). Robot still circled — lb/rb hip mean = −0.74/−0.90, rear hips stuck at −1.0. L/R asymmetry exploit survived retraining. |
| `hardware_run_log/v52/` | — | — | 24 | **Scale Clamping:** Lowered HIP/THIGH_DELTA_SCALE. Still circled; rear-right knee drag detected (`rb_calf` maxed at +0.634 rad). |
| `hardware_run_log/v53/` | — | — | 24 | **Runtime Hip Cap + Knee Fix:** ±0.65 rear-hip cap and rear calf boost reduced 1.65→1.30. Cap hit 0% saturation but mean stayed −0.74. Circling unchanged. Retraining required → `rew_yaw_drift=-30`, `rew_hip_asym=-1.0` added. |
| `hardware_run_log/v54/` | 1628 | 68s | 24 | **Bus Chatter Root-Caused:** 9 recovery events all triggered by `gyro_mag>80` from STM32 serial IMU crosstalk. Chassis physically stable throughout. Fix: 3-sample per-axis median filter (`_ingest_gyro()`) added to `pug_rl_node.py`. |
| `hardware_run_log/v55/` | 1213 | 50s | 24 | **Gyro Filter Working, New Root Cause:** 7 recovery events; `gyro_mag>200` = 0 occurrences. Recoveries triggered by servo desync gate: oscillatory hip saturation pattern (`lf=+1, rf=+1, lb=−0.79, rb=−0.79`). Hip cap extended to all 4 hips; rate-limiter added; desync threshold raised 120→150. |
| `hardware_run_log/v56/` | 1021 | 43s | 24 | **Hip Cap + Rate-Limiter Insufficient:** 6 recovery events, `pwm_delta>100` in 6.9% of steps. Policy has learned the oscillatory hip pattern as a stable attractor. **Retraining queued (Run 43):** hip-weighted L2 (`W=−0.25`) and hip action rate penalty (`W=−0.50`) added to `rospug_env.py`. |
| `hardware_run_log/v57/` | — | — | 30 | **Run 43 Policy Deploy:** Attempted to fix RF calf circling asymmetry. Asymmetry still persisted. |
| `hardware_run_log/v58/` to `v59/` | — | — | 30 | **8-dim Residual Control Failures:** Residual offset architecture caused persistent asymmetry and circling. Hardcoded calf/hip multipliers restricted policy learning. Decided to migrate to PMTG absolute amplitude control. |
| `hardware_run_log/v60/` | 963 | 35.7s | 30 | **PMTG 16-dim Absolute Amplitude:** First hardware run of new architecture. Excellent thigh symmetry (|LF-RB|=0.0034 rad) and zero circling! However, progressive gait degradation observed over 35s. |
| `hardware_run_log/v61/` | 705 | 23.5s | 30 | **Gait Degradation Root-Caused:** Found RF calf stuck at minimum limit (0.507 rad) for 25–50% of steps, dragging foot. Traced to `rew_action_diag_asym` explicitly ignoring calf. Added `calf_diag_diff` to penalty and queued fresh training. |
| `hardware_run_log/v62/` to `v67/` | ~1000 | ~40s | 30 | **GPO Beta Bug & Saturation Analysis:** Policy operated constantly at limits (100% saturation spikes, ~50% mean). Root-caused to a fragile RL iteration (`t`) math bug in `rospug_env.py` that caused Gompertz beta to jump to 1.0 instantly or pin at 0.1 depending on the Isaac Lab version. Fixed robustly. Added `rew_scale_joint_pos_err=-0.2` to explicitly penalise actuator tracking error. Retraining queued. |
| `hardware_run_log/v68/` | 1044 | 44.3s | 23.5 | **New Model (Run 44.3, fresh scratch) — Good leg movement, calf saturation.** Hip circling exploit eliminated (net_yaw_torque=−0.041, 0% hip saturation). Recovery 8.6% (↓ from 14.4%). However, calf logits pinned at ±1.0 clip for 73–97% of steps (calf_rf: 97.7%) — aggressive stance driving destabilising foot-strikes. **Fixes: `PMTG_CALF_AMP_MAX` reduced 0.80→0.65 rad; `saturation_frac` metric fixed to use raw ONNX output.** |
| `hardware_run_log/v69/` | 1577 | 66.9s | 30 | **Baseline with hip penalty, no VE.** Saturation 67% (vs 49% in v70 — hip penalty working). Mean recovery interval 10.4s, Servo #8 (RF Calf) lowest span (max 92 vs 119–140). Roll/pitch actually *improve* in 2nd half (6.9°→6.3°). vel_est = nav filter output (not VE). See [`v69/README.md`](hardware_run_log/v69/README.md) for v69 vs v70 comparison. |
| `hardware_run_log/v70/` RUN1 | 908 | 55.1s | 30 | **ONNX VE active.** 4 recoveries, mean interval 12.8s. Roll mean 4.89°. Action saturation 49% (↓ from 67%). Servo #10 (RB Hip) lowest span (max 92). OS stall max 86ms. |
| `hardware_run_log/v70/` RUN2 | 1443 | **88.5s** | 30 | **Historic best run.** 7 recoveries, mean interval 11.7s. See [`v70_log_analysis.md`](hardware_run_log/v70/v70_log_analysis.md). Note: This run preceded the discovery of massive kinematics and IMU unit bugs. |
| `hardware_run_log/v71/` to `v91/` | — | — | 30 | **IMU Unit Bug & A-Frame Recovery:** Discovered IMU gyro was publishing raw `degrees/s` to the RL policy instead of `radians/s` (57x error, fixed in v90). Validated new A-frame stable recovery stance. |
| `hardware_run_log/v92/` | — | — | 30 | **Thigh Direction Fix:** URDF vs hardware mathematical mapping completely overhauled. Left legs use `+ctrl` and right legs use `-ctrl` to ensure all thighs move forward on decreasing PWM. |
| `hardware_run_log/v97/` | — | — | 30 | **The Strong CW Yaw:** Robot spinning due to massive `thigh_offset` imbalance (42 PWM). Fixed in v98 via diagonal symmetry averaging (LF+RB, LB+RF). |
| `hardware_run_log/v100/` | — | — | 30 | **Calf Direction Inversion:** Calves were dragging (pushing down instead of up during swing). Audited and fixed all four calf signs against physical ground truth. |
| `hardware_run_log/v101/` | — | — | 30 | **The Violent Jump:** Robot kicked violently on RL takeover. Root-caused to CPG timer running during `prepos` phase. Fixed by freezing CPG (`t=0`) until walking begins. |
| `hardware_run_log/v102/` | — | — | 30 | **FR Calf Jammed:** FR_calf mechanically inverted compared to others. Jammed at limits. Fixed by inverting its specific `ctrl` mapping. |
| `hardware_run_log/v111/` | — | — | 20 | **Backward Walk & Offset Dominance:** Stance legs sweeping forward because `thigh_offset` ≥ `thigh_amp`. Fixed by dynamically clipping `thigh_offset` to ±50% of amplitude. Forward walking restored! |
| `hardware_run_log/v112/` | — | — | 20 | **Historical v112 setup:** The logged 1.40 s period and `resume_start_iter=9800` describe that run only; they are superseded by the current 1.90 s baseline and fresh-run offset 0. |
| `hardware_run_log/v113/` to `v126/` | — | — | 20 | **Kinematics & Filter Parity Sync:** Corrected visualizer calf polarity convention; removed unmodeled `alpha_arr[11]` BL hip filter and `K_LEAD_LF_CALF` predictive lead to mirror training; synchronized trot period to 1.90 s and dynamic duty factor to [0.70, 0.75]. |
| `hardware_run_log/v127_cpg_only/` | 626 | 31.3s | 20 | **Unified Hardware-Semantic Thighs & 0.28 rad Stance Cap:** Open-loop CPG diagnostic run ([video: 2026-10-12.mp4](hardware_run_log/v127_cpg_only/2026-10-12.mp4)). Verified shared forward-positive coordinate semantics for both flanks; delegated side-specific PWM polarity to `_action_to_pwm`. Stance depth ceiling capped at 0.28 rad. |
| `hardware_run_log/v128/` | 540 | 28.0s | 20 | **RL Policy Deployment:** Fresh policy evaluation with unified coordinates. Robust forward walking achieved; isolated back-right (BR) knee ground contact. Log confirmed good forward stride with persistent right-leaning tilt (+7.16° mean roll) and BR calf servo lag (+18 PWM mean readback error). |
| `hardware_run_log/v129/` | 476 | 24.6s | 20 | **Roll Compensation Ablation (`K_ROLL = 0.0`) & Calf Extension Clamping:** Controlled ablation test isolating the roll-feedback hypothesis (`roll_comp_gain: 0.0`). Confirmed body roll (+9.6° mean, 23.3° peak) was not caused by roll feedback gain. Applied symmetrical calf ground-extension limits (ID 3/9 upper clamp 520 PWM, ID 6/12 lower clamp 480 PWM). |
| `hardware_run_log/v130/` | 1143 | 60.1s | 20 | **Ground-Extension Clamping Validation (60s continuous):** Tested 520 PWM (ID 3/9) and 480 PWM (ID 6/12) ground-extension caps. Zero recovery events in 60.1s; pitch leveled to +0.51° mean (no tilt spikes); roll peak dropped to 15.7°; BR servo lag dropped from +18 to +9.7 PWM. Added symmetrical swing-lift limits (ID 9 min 470 PWM, ID 12 max 530 PWM). |
| `hardware_run_log/v131/` | 940 | 49.7s | 20 | **Breakthrough Straight-Line Stride:** Evaluated symmetric rear calf clamping (ID 9 [470, 520], ID 12 [480, 530]). Robot walks almost completely straight: mean yaw rate dropped to +0.014 rad/s (~0.8°/s); mean roll dropped to +2.50° (peak 7.4°); mean pitch leveled to -0.18° (std 2.65°); zero recovery events. BR servo tracking error dropped to +5.2 PWM. |
| `hardware_run_log/v132/` | 1328 | 69.1s | 20 | **New Policy Deploy & Dynamic Cadence Acceleration:** Deployed fresh Run 48 model (decoupled forward/lateral objectives). Clean continuous walking for 69.1s with near-zero yaw drift (+0.0057 rad/s). Diagnosed 2-leg diagonal support tilt caused by slow 1.90s trot period (~0.51s swing window allowing gravity to topple unsupported rear corner). Accelerated default cadence to 1.00s (~0.27s swing window) with parameterized `~trot_period_s` and `~cpg_omega_scale` support. |
| `hardware_run_log/v133/` | 999 | 50.0s | 20 | **Rear Calf Ground-Extension Saturation Analysis:** Tested 1.00s trot period. Telemetry revealed 66% saturation at 520 (BR) and 480 (BL) ground clamps; prompted widening rear ground clamps to allow full push-off. |
| `hardware_run_log/v134/` | 900 | 45.0s | 20 | **CPG Omega Scale Sweep ($\omega=0.9$):** Evaluated intermediate cadence frequency scaling (`cpg_omega_scale: 0.9`). Maintained straight tracking with stable foot-ground phase transitions. |
| `hardware_run_log/v135/` | 1294 / 788 | 64.7s / 39.4s | 20 | **Cadence vs Stability Sweep ($\omega=0.8$ vs $1.0$):** Compared full-speed 1.00s cadence against smoothed $\omega=0.8$ (1.25s cadence). Lower roll oscillations confirmed at $\omega=0.8$. |
| `hardware_run_log/v136/` | 1206 | 60.3s | 20 | **Duty Factor 0.60 Validation & Timing Baseline:** 60.3s continuous run with 0 recoveries. Validated 50ms 4-leg support transition overlap; archived reproducible timing baseline (`DATA/v136_timing_summary.json`: mean 50.00ms, p95 52.95ms, 0 intervals >100ms). Observed high front acceleration spikes leading to front swing softening. |
| `hardware_run_log/v137/` | 1170 | 59.1s | 20 | **Expanded Rear Calf Limits & Soft Touchdown Validation:** 59.1s continuous run with 0 recoveries. Validated expanded rear ground limits (BR 540, BL 460) eliminating stance saturation (0.0% stance saturation vs 66% in v133). Soft front swing limit (`0.24 rad`) yielded flat pitch (+1.02° mean) and straight heading (-0.067°/s yaw drift). All 4 thighs operated with 0.0% saturation over ~19° symmetric strokes. |
| `hardware_run_log/v138/` | 634 | 31.7s | 20 | **Run 52 Model Evaluation & Roll Lean Analysis:** Evaluated fresh Isaac Lab policy. 118% higher speed ($v_x = 0.183\text{ m/s}$), but identified $+1.48^\circ/\text{s}$ left yaw drift driven by $+6.9^\circ$ rightward roll lean under $k_\text{roll}=0.0$. |
| `hardware_run_log/v139/` | 388 / 410 | 19.4s / 20.5s | 20 | **Roll Compensation Gain Sweep ($k_\text{roll}=0.15$ vs $0.25$):** Discovered zero-drift equilibrium near $k_\text{roll} \approx 0.08$. Unconstrained rear swing lift unmasked knee ground strikes ($a_z > 30\text{ m/s}^2$). |
| `hardware_run_log/v140/` | 682 | 34.1s | 20 | **Knee Strike Prevention Validation:** Clamped rear calf swing lift (`BR [470, 540]`, `BL [460, 530]`), successfully eliminating back knee ground strikes during swing. |
| `hardware_run_log/v141/` | 740 | 37.0s | 20 | **Roll Gain Sweep Validation ($k_\text{roll}=0.20$):** Tested intermediate roll gain; observed rightward bias over-compensation at $0.20$. |
| `hardware_run_log/v142/` | 715 | 35.8s | 20 | **Roll Gain Tuning ($k_\text{roll}=0.10$):** Evaluated near-equilibrium roll gain; reduced left drift while maintaining stable diagonal support. |
| `hardware_run_log/v143/` | 699 | 34.9s | 20 | **Straight-Line Tracking Benchmark ($k_\text{roll}=0.40$):** High roll gain generated strong lateral hip restoring moment, reducing yaw drift to $+0.0118\text{ rad/s}$ ($+0.68^\circ/\text{s}$, $R = 15.7\text{ m}$). |
| `hardware_run_log/v144/` | 695 | 34.7s | 20 | **Repeatability Check ($k_\text{roll}=0.40$):** Re-tested $k_\text{roll}=0.40$ to verify persistence of heading correction and lateral stance margins. |
| `hardware_run_log/v145/` | 684 | 34.1s | 20 | **Zero-Roll Ablation Evaluation ($k_\text{roll}=0.0$):** Confirmed native left drift ($+1.83^\circ/\text{s}$, $R = 5.8\text{ m}$) under neutral hips, proving hip splay was actively counteracting drift. |
| `hardware_run_log/v146/` | 768 | 38.4s | 20 | **High Roll Compensation Evaluation ($k_\text{roll}=0.40$):** Extended 38.4s run; active hip splay ($511 / 488\text{ PWM}$) reduced yaw drift by $26\%$ to $+1.35^\circ/\text{s}$. |
| `hardware_run_log/v147/` | 693 | 34.6s | 20 | **Uncompensated Native Drift Characterisation ($k_\text{roll}=0.0$):** Measured raw unassisted dynamics; severe left drift ($+2.85^\circ/\text{s}$) driven by diagonal thigh drive disparity (BL $+29.0\text{ PWM}$ vs BR $+15.9\text{ PWM}$). |
| `hardware_run_log/v148/` | 736 | 36.8s | 20 | **Yaw Steering Polarity Inversion Discovery:** Evaluated differential thigh steering; discovered inverted polarity on left legs was pushing left legs forward during left turn, reinforcing drift ($+2.64^\circ/\text{s}$). |
| `hardware_run_log/v149/` | 618 / 677 | 30.9s / 33.9s | 20 | **Corrected Steering Polarity Sweep ($k_\text{yaw}=0.40$ vs $0.80$):** Polarity fix cut drift by up to $39\%$ ($+1.61^\circ/\text{s}$). Doubling gain saturated against $\pm 0.04\text{ rad}$ authority clamp. |
| `hardware_run_log/v150/` | 915 | 45.8s | 20 | **EMA Filtering & Deadband Evaluation:** Added EMA $\alpha=0.10$ and $0.02\text{ rad/s}$ deadband; drift persisted at $+1.57^\circ/\text{s}$, proving software filters cannot fix physical stance loading asymmetry. |
| `hardware_run_log/v151/` | 656 | 32.8s | 20 | **Aggressive Sweep & Ground Extension Clamp Resolution:** High-speed run ($v_x=0.25$, $d_f=0.65$) diagnosed swing window compression foot-slamming and pitch height tilt. Resolved by clamping calf ground extension to $[495, 505]\text{ PWM}$ across all 4 legs. |
| `hardware_run_log/v152/` | 742 | 37.1s | 20 | **Ground Extension Clamp Validation & Attitude Stabilization:** Validated $[495, 505]\text{ PWM}$ clamps under nominal cadence ($\omega=0.80$, $d_f=0.60$). Roll variance cut by 47% (+4.13° mean), pitch variance cut by 61% (-1.55° mean), yaw drift reduced by 65% to +1.00°/s (+0.0175 rad/s). Isolated residual FR foot-slam to right roll tilt and unconstrained FR swing lift. |



### v3 Run Root Cause Analysis (`pug_rl_20230302_215941.jsonl`)

The v3 run ran for **57 seconds without falling**, a major improvement. However the robot twitched in place and rotated instead of walking forward. Deep JSONL telemetry analysis identified three root causes:

#### 🔴 Bug 9 — `vz` stuck at -1.5 m/s for entire run (gravity subtraction error)
```
vz_est: mean=-1.497  min=-1.500  max=-0.270
```
`vel_est.z` hit the -1.5 m/s clip ceiling at step 6 and **never recovered for 57 seconds**. The `remove_gravity()` function does not perfectly zero the vertical accelerometer component when the robot is stationary. The leaked signal integrates into a permanently saturated `vz`. The policy observed that it was in permanent free-fall for the entire run.  
**Fix:** Force `self._lin_vel[2] = 0.0` after every integration step. The robot walks on flat ground; vertical velocity is always meaningless and always corrupted.

#### 🔴 Bug 10 — Servo bus vibration coupling into IMU (gyro = 42 rad/s mean)
```
gyro_mag: mean=42.47 rad/s  max=151.76 rad/s
```
The STM32 mechanically vibrates from sending 30 Hz position commands to 12 bus servos. This vibration couples into the chassis-mounted IMU. The policy was trained in Isaac Lab where gyro rarely exceeds **5 rad/s**, but received **8–30× larger** values as its angular velocity observation. The result: the policy continuously panicked and saturated 54.8% of its outputs.  
**Fix:** Clamp gyro observation to `±15 rad/s` (`GYRO_CLIP`) before passing to the policy. Real body rotation during trot never exceeds this threshold; servo vibration does.

#### 🔴 Bug 11 — Systematic yaw torque bias (net left-spin = -1.07)
```
delta_hip[lf]: mean=-0.142   delta_hip[lb]: mean=-0.633
delta_hip[rf]: mean=+0.443   delta_hip[rb]: mean=-0.152
Net yaw torque (left - right): -1.07
```
Left hips averaged negative (backward), right hips averaged positive (forward). This is a continuous left-yaw command, confirmed as a secondary effect of bugs 9 & 10: corrupted observations caused the policy to compensate for phantom velocities with asymmetric hip forces. Expected to self-correct once observations are clean.

---

### v4 Run Root Cause Analysis & Hardware Fixes (`pug_rl_20230302_210927.jsonl`)

The v4 run recorded 95 seconds of operation but exhibited two critical failure modes: recovery gate cycling every ~0.75s (72 triggers in 95s) and foot dragging/slipping. JSONL telemetry and cross-codebase audit revealed four root causes and guided key hardware safety additions:

#### 🔴 Bug 12 — Residual IMU Velocity Error on Recovery Exit (Rapid Recovery Cycle)
```
Recovery exit vel_est: vx = +0.20 to +0.23 m/s (target cmd_vx = 0.005 m/s)
Mean time between recovery events: 0.75s
```
During a fall or recovery sequence, the chassis tumbles and IMU integration accumulates phantom horizontal velocity (`~0.20 m/s`). When recovery handed control back to RL, `_lin_vel` was not reset. The policy saw a velocity tracking error 40× larger than its target command, panicked, saturated outputs, and re-triggered recovery within 0.5s.  
**Fix:** Explicitly zero `self._lin_vel[:] = 0.0` inside `pug_rl_node.py` immediately upon recovery completion.

#### 🔴 Bug 13 — Duty Factor Ignored `gait_id` in Hardware CPG (Foot Dragging / Ground Slipping)
```
lf_calf cmd=0.0: 39.6% of steps
rf_calf cmd=0.0: 40.8% of steps
```
`_cpg_to_joints()` in `pug_rl_node.py` hardcoded `dynamic_duty_factor = max(0.40, min(0.75, 0.75 - 0.5 * abs(self.cmd_vx)))`, ignoring `gait_id`. This forced Trot (`gait_id=1`) to use Walk duty factor (~0.75), compressing the swing phase into a 25% window. The rectified calf formula `max(0.0, ...)` held calves at `0.0` (unfolded/straight) for 75% of the cycle, dragging feet along the ground.  
**Fix:** Restored gait-dependent duty factor calculation matching `rospug_env.py` (`0.50 - 0.25*v` for Trot, `0.75 - 0.375*v` for Walk).

#### 🔴 Bug 14 — Inverted Roll Compensation (`K_ROLL`) Sign
In `pug_rl_node.py`, left legs subtracted `K_ROLL * roll` (`-=`), whereas `rospug_env.py` added `0.8 * roll` (`+=`). When the robot rolled right, the hardware CPG pulled left legs *up*, fighting the RL policy's corrective down-press and causing severe lateral oscillation.  
**Fix:** Corrected `K_ROLL` signs in `_cpg_to_joints()` to match `rospug_env.py`.

#### 🛡️ Hardware Safety & Verification Enhancements
1. **Stand-Up Servo Verification:** Post-initialization standup sequence polls all 12 servos; node aborts with `FATAL` log if 0/12 servos report back, preventing open-loop operation on dead servos.
2. **Stuck-Servo Recovery Gate:** Integrated `pwm_delta` (command vs actual PWM) tracking into recovery gate. If any servo desyncs by >120 PWM for 2+ consecutive steps, recovery is automatically triggered.
3. **Gyro Recovery Threshold Tuning:** Lowered recovery gate threshold from 300 rad/s to **80 rad/s** to reliably catch tumbles while ignoring normal trot vibrations (~15 rad/s).

> **Critical findings from all runs:**
> 1. Original runs: `roll=0.0° pitch=0.0°`. The quaternion reconstruction fix has been applied.
> 2. Asymmetrical limp: patched via `W_ACTION_MAG` penalties and `±0.015m` CoM DR.
> 3. 100° servo hard limit + recovery gate added to prevent mechanical binding.
> 4. **Fake Joint Data:** Node used raw commands as encoder feedback → infinitely fast servo assumption. Fixed via first-order LPF actuator model (τ=0.04s).
> 5. **Actuator collection kinematics bug:** Wrong 180° mapping and `750` neutral. Rewritten.
> 6. **Ghost Actuator Bug:** 50% CPG amplitude scale-down caused policy saturation and backflips. Removed; policy retrained natively at `THIGH_AMP=0.125, CALF_AMP=0.36`.
> 7. **Backward walking:** All thigh signs inverted in URDF. Fixed in `_action_to_pwm`.
> 8. **Violent pitch:** Missing `default_joint_pos` offset in node — 0.15 rad front thigh error. Fixed.
> 9. **vz stuck at -1.5:** Gravity subtraction error on Z. Fixed by zeroing `lin_vel[2]`.
> 10. **Servo vibration in gyro:** Bus chatter = 42 rad/s mean. Fixed by 15 rad/s clip.
> 11. **Yaw bias:** Secondary effect of 9 & 10. Expected to resolve with clean obs.
> 12. **Residual IMU Vel on Recovery Exit:** Phantom velocity caused rapid 0.75s recovery cycles. Fixed by zeroing `lin_vel` on recovery exit.
> 13. **Duty Factor Ignored Gait ID:** Hardcoded 0.75 duty factor compressed trot swing phase, causing foot drag. Fixed with gait-dependent duty factor.
> 14. **Inverted `K_ROLL` Sign:** Inverted roll compensation fought RL policy during roll events. Fixed to match `rospug_env.py`.
> 15. **Open-Loop Servo Protection:** Added stand-up servo polling verification & stuck-servo `pwm_delta` recovery gate.
> 16. **Front Leg Chassis Stall (v11):** Double-dipped thigh offset pushed physical servo horns into the 23° chassis plastic (PWM 795). Fixed by relying strictly on CPG math (v12).
> 17. **Alpha Blending Misalignment:** Raw RL action `[-1, 1]` caused gait extrapolation. Remapped to `[0, 1]` to match Isaac Lab (v12).
> 18. **Four-Bar Calf Dragging:** Linear radian scaling under-actuated the physical calves. Applied 2.0x multiplier to overcome mechanical disadvantage (v13).
> 19. **57x Gyro Error (v90):** Hardware IMU published raw `degrees/s` instead of `radians/s` to the policy, causing massive over-reaction. Fixed via `math.radians()`.
> 20. **Left/Right Thigh Kinematics (v92):** URDF sign conventions were fundamentally misaligned with physical servos. Proved all hardware thighs must decrease PWM to move forward.
> 21. **Diagonal Offset Asymmetry (v97):** Unconstrained policy offsets caused 42-PWM left/right bias and strong CW turning. Fixed via `avg(LF,RB)` and `avg(LB,RF)`.
> 22. **Calf Direction Inversion (v100):** CPG commanded UP but calves physically went DOWN. Remapped all four calf signs to ground truth slopes (two positive, two negative).
> 23. **Prepos CPG Phase Lag (v101):** CPG time accumulator running during 2s `prepos` caused violent snap-jumps upon RL takeover. Fixed by freezing CPG timer at 0.0.
> 24. **Thigh Offset Dominance (v109):** Offset > Amplitude caused stance legs to sweep forward, pushing the robot backward. Fixed by dynamically clipping offset to ±50% of amplitude.

### v23-v29 Run Root Cause Analysis (Explosive Startup & Neutral Stance Mirage)

#### 🔴 Bug 23 — Explosive Thigh Swings on Startup
- **Observation (v23-v27):** The moment the RL loop started, the thighs swung violently, often triggering immediate recovery.
- **Root Cause:** `HW_THIGH_SCALE` was set to `2.8` (leftover from an older debugging phase). The base `THIGH_AMP` was `0.28 rad`, meaning the commanded amplitude was `0.28 * 2.8 = 0.784 rad` (~45°), causing massive leg swings that physically couldn't be executed at 2.0 Hz.
- **Fix:** Reduced `HW_THIGH_SCALE` back to a realistic `0.90`.

#### 🔴 Bug 24 — The Step-1 EMA Smoothing Artifact
- **Observation (v28-v29):** The robot stood up perfectly flat, but the moment the RL loop took over (Step 1), the legs "snapped", looking like a neutral stance error.
- **Root Cause:** The startup sequence `NEUTRAL_STAND` targeted `default_joint_pos` (which contains Isaac Lab's -0.15 rad thigh offset, sending thighs to PWM 664/336). However, the EMA smoothing array `_pwm_cmd_prev` was initialized to the *physical* zeros (700/300). On Step 1, the EMA algorithm blended the two, causing an instantaneous 20-PWM snap on the thighs before the policy even output an action.
- **Fix:** Seeded `_pwm_cmd_prev` dynamically using the exact `pwm_vals` sent during the standup write, completely eliminating the Step 1 discontinuity.

#### 💡 Hardware Insight — The Hip Encoder Offset "Mirage"
- **Observation (v29):** The telemetry log showed a constant error on the hips: commanded PWM was `500`, but `pwm_actual` was `~395` (FR) and `~595` (FL/BR). `pwm_delta` was perpetually ~100. It looked like the hips were failing to reach neutral.
- **Root Cause:** This is **not a tracking error**. Because the bus servo horns are press-fit onto splines during physical assembly, their mechanical center (flat stance) often doesn't perfectly align with the internal magnetic encoder's zero. Commanding `500` physically places the leg perfectly flat, but the encoder reads `395` due to this assembly rotation. 
- **Conclusion:** The commanded `500` neutral is physically correct. The constant ~100 delta is a harmless readback offset inherent to the hardware build. No fix required.

### Stage 1 Omnidirectional Hardware Deployment Root Cause Analysis (v157 & v158)

#### 🔴 Bug 25 — IMU Publisher Thread Race Condition
- **Observation:** On launch with Jetson Nano hardware connected, `pug_rl_node.py` crashed during startup in Thread-7:
  `AttributeError: 'PugRLNode' object has no attribute '_imu_pub'` (or `_attitude_yaw`).
- **Root Cause:** `self._imu_thread.start()` was spawned before initializing `self._imu_pub = rospy.Publisher(...)` and `self._attitude_yaw = 0.0`. When the operating system scheduled the IMU poll thread immediately, it attempted to access uninitialized node attributes.
- **Fix:** Moved publisher creation and initial orientation variables prior to thread launch, and added defensive `getattr(self, '_imu_pub', None)` checks inside `_imu_poll_thread`.

#### 🔴 Bug 26 — Zero-Command Calf Pumping & Involuntary Rotation in Neutral Stance
- **Observation:** Under `use_dynamic_cmd_vel:=true`, before receiving any keyboard input ($v_x = v_y = \omega_z = 0$), vertical calf pumping caused the robot to rotate in place on the rubber mat.
- **Root Cause:** Policy actions retained a minimum calf amplitude ($\text{CALF\_AMP\_MIN} = 0.38\text{ rad}$) for foot clearance during locomotion. Because CPG phase integration continuously incremented $\theta_i$ even at zero commanded velocity, minor physical servo spline disparities produced unbalanced vertical ground forces.
- **Fix:** Implemented a stationary stance gate:
  `_cmd_speed = abs(vx) + abs(vy) + 0.15 * abs(yaw)`
  When `_cmd_speed < 1e-3`, CPG phase integration pauses ($\dot{\theta}_i = 0$), and `motion_scale = np.clip(_cmd_speed / 0.04, 0.0, 1.0)` smoothly scales joint command deltas to 0. In neutral stance, all 12 servos lock into an unwavering stationary posture.

#### 🔴 Bug 27 — Bilateral Joint Observer Observation Asymmetry (Left Leg Sign Inversion)
- **Observation:** Teleoperation left turns were rapid and responsive ($\omega_z \approx +0.32\text{ rad/s}$), but right turns were sluggish ($\omega_z \approx -0.08\text{ rad/s}$).
- **Root Cause:** Isaac Lab defines leg joints in side-local coordinates with left-side thighs and calves mirrored (`THIGH_SIGN = -1, CALF_SIGN = -1`). On hardware, the software joint observer fed unmirrored commands directly into policy observations (`obs[12:36]`), creating a severe out-of-distribution observation shift on the left leg that dampened rightward turning authority.
- **Fix:** Applied `isaac_obs_sign = [1, 1, 1, 1, -1, -1, 1, 1, -1, -1, 1, 1]` to software joint observer inputs (`obs_ctrl = ctrl * isaac_obs_sign`), and increased kinematic steering prior authority ($k_{\text{yaw\_thigh}} = 0.20, k_{\text{yaw\_hip}} = 0.14$). Bilateral pivot turning symmetry was restored (Left $+0.32\text{ rad/s}$ vs. Right $-0.24\text{ rad/s}$).

#### ⚡ Feature — Asynchronous Non-Blocking JSON Telemetry Logger
- **Problem:** Synchronous `json.dumps()` and blocking disk writes on the Jetson Nano introduced 5–15 ms latency spikes, compromising the 20 Hz (50 ms) real-time control loop margin.
- **Implementation:** Created a threaded queue logging architecture with `queue.Queue(maxsize=3000)` and a dedicated background daemon worker (`_log_worker`). In the 20 Hz control loop, `self._enqueue_log()` executes `put_nowait()` in $<5\ \mu\text{s}$. The worker thread serializes JSON and flushes 64 KB buffered chunks to disk (`buffering=65536`). Reused cached `self._last_cmd_list` from `_publish_joints()` to avoid double-evaluating cubic PWM calibrations.
- **Result:** Loop execution latency stabilized at $9.9\text{ ms}$ ($>40\text{ ms}$ headroom), with 0% dropped frames across continuous hardware trials.

#### 🎯 Calibration — Dynamic Feedforward Yaw Trim (`yaw_trim = -0.10 rad/s`)
- **Problem:** Physical quadruped chassis exhibited natural counter-clockwise yaw bias during straight trot ($+0.047\text{ rad/s}$ CCW drift).
- **Implementation:** Formulated velocity-scaled feedforward trim in `_cpg_to_joints()`:
  $$\text{trim\_scale} = \text{clip}\left(\frac{v_x^{\text{cmd}}}{v_{x,\text{nom}}}, 0.0, 1.4\right)$$
  $$\omega_z^{\text{eff}} = \omega_z^{\text{cmd}} + \omega_{\text{yaw\_trim}} \cdot \text{trim\_scale}$$
- **Empirical Validation (`v158_dynamic_key`):**
  - `yaw_trim = -0.06`: net $\omega_z = +0.0205\text{ rad/s}$ ($+1.18^\circ/\text{s}$ drift, $+25.1^\circ$ error over 21.4s)
  - `yaw_trim = -0.08`: net $\omega_z = +0.0051\text{ rad/s}$ ($+0.29^\circ/\text{s}$ drift, $+6.5^\circ$ error over 22.2s)
  - `yaw_trim = -0.10`: net $\omega_z = \mathbf{-0.0089\text{ rad/s}}$ ($\mathbf{-0.51^\circ/\text{s}}$ drift, total heading error $-13.5^\circ$ over 26.5s, verified visually laser-straight). Defaulted in `pug_rl_hw.launch`.

### Asymmetric Rear-Swing Deployment, IMU Rotation Fix & Closed-Loop Yaw Stabilization (`v183–v192`)

#### 🔴 Bug 28 — IMU `+90° CCW` XY Frame Swap (`v183 -> v185`)
- **Observation (`v183`):** Deploying `arm1_omni_rear_swing_seed_2026` (`model_2000.pt`, sha `cb35c235`) produced a severe static `+12.56°` roll bias, `-0.95° ± 7.25°` pitch swing, and saturated left/right hips (`515.1 / 517.1` vs `484.5 / 482.2` PWM).
- **Root Cause:** `Board.get_imu()` raw XY sensor axes were rotated 90° relative to the ROS body frame (`raw +X = Left (+Y_ros)`, `raw +Y = Backward (-X_ros)`), causing physical pitch motion to leak into ROS `roll` and trigger spurious `k_roll = 0.35` lateral hip lean.
- **Fix:** Added `_raw_imu_xy_to_ros(x, y) -> (-y, x)` in `pug_rl_node.py` across IMU complementary filter & ROS publisher paths and rotated `IMU_GYRO_BIAS` / `IMU_ACCEL_BIAS` accordingly. Mean roll immediately centered (`-0.06°` in `v185`) with hips re-centered (`497.5 / 500.4 / 499.8 / 497.4`).

#### 🔴 Bug 29 — Servo Interpolation Damping, Rear Squat & Asymmetric Swing Overload (`v185 -> v189`)
- **Observation (`v185`):** Once roll bias cleared, roll std remained large (`8.07°`) and rear squat produced `-13.52°` mean pitch (`-20.3°` peak), while slow servo interpolation damped active lift.
- **Root Cause:** (1) Commanding `self._dt * 1.1` (`55 ms`) servo move time interpolated past the `50 ms` control tick; (2) full `calf_scale_rear=1.0`, `calf_swing_limit_rear=0.50` over-drove rear swing relative to `trot_duty_factor=0.60`.
- **Fix:** Set `bus_servo_set_position(min(0.015, self._dt), cmd_list)` (`15 ms`), raised `trot_duty_factor=0.66`, calibrated `calf_scale_rear=0.72` & `calf_swing_limit_rear=0.28`, opened `calf_stance_pwm_margin=12.0` (`536 R / 464 L`), and balanced thigh trims (`thigh_offset_trim_front=-0.10`, `thigh_offset_trim_rear=-0.16`). In `v190` (`trial106`, `30.0 s` / `600` steps), pitch steadied at `-2.59° ± 2.35°` and roll at `+1.88° ± 2.77°`.

#### 🎯 Calibration — Startup Z-Gyro Bias + Closed-Loop Heading & Rate Yaw Control (`v190 -> v192`)
- **Problem:** Even with balanced gait (`v190/trial106`), uncompensated CCW drift accumulated `+52.35°` over 30s.
- **Implementation:** (1) Added startup residual Z-gyro bias calibration (`_imu_gyro_z_bias`) subtracted from every `gz` sample and stand-up heading lock (`_yaw_target_rad`); (2) added `_compute_effective_yaw()` combining feedforward `yaw_trim = -0.07` with closed-loop heading-hold (`k_yaw_heading = 0.80`) and `0.45 s`-LPF gyro-Z rate damping (`k_yaw_rate = 0.40`), leaving policy observation `obs[2] = cmd_yaw` clean (`pug_highlevel_nav.launch` uses `k_yaw_heading = 0.0, k_yaw_rate = 0.30`).
- **Result (`v192/trial108`, `30.0 s` / `600` steps):** `yaw_deg = +1.66° ± 1.68°` (end **`+1.36°`**, vs `+52.35°` pre-fix), `roll_deg = -0.22° ± 2.75°`, `pitch_deg = -3.01° ± 2.38°`, `loop_dt = 50.00 ms` (`[49.27..50.88] ms`), `0.00%` action saturation, **0 recoveries**.

#### 🔧 Post-`v192` Runtime Refinements (`2026-11-18/19`)
- **Launch `yaw_trim` tuning:** Updated `yaw_trim` default in `pug_rl_hw.launch` and `pug_highlevel_nav.launch` from `-0.07` to `-0.0775` (`pug_rl_node.py` fallback remains `-0.07`).
- **Post-clamp observer feedback (`~observer_use_post_clamp = True`):** Added `_pwm_to_ctrl_angles(pwm_arr)` in `pug_rl_node.py` to invert post-clamp PWM commands back into hardware `ctrl` angles prior to updating the software joint observer (`obs[12:36]`).
- **Direct neutral-stand torque engagement:** Hardware startup engages and holds torque directly at the `stand.d6a` neutral posture via `self.board.bus_servo_set_position(1.0, self._neutral_stand_cmd_list())`, avoiding per-servo `bus_servo_enable_torque()` (`0x0B` unload).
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
| **Hardware sync — `DR_LATENCY_RANGE` calibrated to 17–23 ms (Test 8)** | ✅ Done |
| **`CMD_VX_RANGE` capped to 0.40 m/s (5.5 Hz actuator bandwidth limit)** | ✅ Done |
| **Phase 6 — HW-sync DR calibration (`mixed_phase6_hw_sync`)** | ✅ Done |
| **Phase 7 — High-speed curriculum attempt (30% bias — caused collapse)** | ✅ Done |
| **Phase 8 — Gentle high-speed curriculum (15% bias — stable)** | ✅ Done |
| **LSTM architecture — `train_lstm.py` with RecurrentPPO + LSTM(512)→FC(256)→FC(128)** | ✅ Done |
| **LSTM Phase 1 — Foundation training (500k steps, ~1,080 eval reward)** | ✅ Done |
| **`pug_rl_node.py` hardware bridge — `SetJointAngle` PWM publisher, IMU fallback, hardware/sim toggle** | ✅ Done |
| **3 successful physical hardware runs (~96s total execution)** | ✅ Done |
| **IMU quaternion reconstruction fix (accelerometer fallback → valid quaternion)** | ✅ Done |
| **JSONL telemetry logging (streaming, crash-safe)** | ✅ Done |
| **Hardware Guardrails: 100° servo limits, IMU stale recovery gate, Vel Ramp-up** | ✅ Done |
| **Domain Randomization: ±0.015m CoM asymmetry injected, W_ACTION_MAG penalty** | ✅ Done |
| **Suicide Collapse Fix: W_TERMINATE penalty increased to -100.0** | ✅ Done |
| **Checkpoint Bug Fix: SaveVecNormalizeCallback added to train_lstm.py** | ✅ Done |
| **Learning Rate Decay: Linear schedule added to train_ppo.py and train_lstm.py to improve late-stage convergence** | ✅ Done |
| **LSTM Phase 2, 3, & 4 — Symmetry recovery and fine-tuning on Kaggle** | ✅ Done |
| **URDF → Isaac Sim pipeline (physics-calibrated)** | ✅ Done |
| **`isaac_sim_assets/` — validated URDF + 14 STL meshes for Isaac Sim import** | ✅ Done |
| **Sim-to-Real Bug Fix: Actuator Data Collection kinematics corrected** | ✅ Done |
| **Sim-to-Real Bug Fix: Joint Mapping, Ghost Actuator, and URDF Stand Pose fixed** | ✅ Done |
| **`default_joint_pos` offset added to node** — matches Isaac Lab `target_pos = ctrl + default` | ✅ Done |
| **K_PITCH hardcoded compensation removed** — policy handles pitch natively | ✅ Done |
| **PWM sign convention verified on hardware** — calves and front hips corrected | ✅ Done |
| **vz gravity leak fixed** — `lin_vel[2]` zeroed after integration | ✅ Done |
| **Gyro vibration clamped** — 42 rad/s servo bus noise → `±15 rad/s` clip in obs | ✅ Done |
| **Comprehensive JSONL telemetry** — per-servo PWM cmd/actual/delta/range, CPG phase, leg stance | ✅ Done |
| **PWM EMA smoothing filter** — α=0.65, 25ms τ, eliminates policy jitter at servo bus | ✅ Done |
| **Round-robin servo readback** — 1 servo/step, no control loop delay | ✅ Done |
| **v3 hardware run: 57s, no falls** — first run with full sign+offset corrections | ✅ Done |
| Create `pug_rl_hw.launch` single-command hardware launch | ✅ Done |
| **Sim-to-Real Bug Fix: Rear Leg Mirror Fix** — 180° back leg signs corrected | ✅ Done |
| **Sim-to-Real Bug Fix: Front Leg Chassis Stall** — double offset removed | ✅ Done |
| **Sim-to-Real Bug Fix: Alpha Blending** — `[-1, 1]` mapped to `[0, 1]` | ✅ Done |
| **Sim-to-Real Bug Fix: Removed 9-dim Alpha Blend** — Synced node with Isaac Lab 8-dim Pure Trot architecture | ✅ Done |
| **Sim-to-Real Bug Fix: Calf Linkage Boost** — 2.0x PWM scaling multiplier applied | ✅ Done |
| **Sim-to-Real Bug Fix: Rear Stance Depth (v43)** — decoupled rear stance depth from swing amplitude | ✅ Done |
| **Sim-to-Real Bug Fix: Duty Factor Alignment (v45)** — eliminated flight phase by raising trot duty factor | ✅ Done |
| Re-run Actuator Data Collection with fixed kinematics mapping | ✅ Done |
| **`collect_actuator_data.py` kinematics fixed** — cubic polynomials match `_action_to_pwm` exactly | ✅ Done |
| **`collect_actuator_data.py --convert-jsonl`** — converts hardware JSONL logs to ActuatorNet dataset | ✅ Done |
| **Actuator dataset collected** — 9,042 steps (7,200 active sweeps + 979 trot + 863 walk) in `data/actuator_calibration/final_dataset/actuator_dataset_merged.json` | ✅ Done |
| Retrain Actuator-Net on final dataset (all 3 combined files) | ✅ Done |
| Retrain RL Policy (Stage 2) in Isaac Lab with corrected CALF_AMP=0.90 + ActuatorNet | ✅ Done |
| **Sim-to-Real Bug Fix: GPO Beta Math Fix** — robust RL iteration calculation to prevent beta schedule collapse | ✅ Done |
| **Sim-to-Real Bug Fix: Joint Pos Error Penalty** — explicit actuator tracking penalty (`rew_scale_joint_pos_err`) | ✅ Done |
| **Migration to 16-dim absolute PMTG architecture** — replaced 8-dim residual offsets to resolve circling | ✅ Done |
| **Sim-to-Real Bug Fix: Calf Diagonal Asymmetry** — `calf_diag_diff` added to penalty | ✅ Done |
| Retrain at 20 Hz (match Jetson actual throughput) | ✅ Done |
| Add orientation noise domain randomisation to `pug_env.py` | 🔲 Next |
| Validate IMU quaternion fix on hardware (verify non-zero roll/pitch in logs) | ✅ Done |
| Loaded actuator dynamics (Tests 6, 7 on ground + `on_ground_standing` matched-voltage suite) | ✅ Done (`data/mitigation_suite/`) |
| **SYNLOCO-VE — integrate VE into ROS deployment node** | ✅ Done |
| **SYNLOCO-VE — VE switched from TorchScript → ONNX Runtime (3.5× speedup, 0.03ms)** | ✅ Done |
| **Fix: `import torch` moved to module level** — eliminates rare 19ms GC spike in `_update_velocity` | ✅ Done |
| **`ve_best_scripted.onnx` exported and deployed** — replaces `.pt` at runtime, no PyTorch needed | ✅ Done |
| **`obs_stats.npz` regenerated** — extracted from current `policy.pt` obs_normalizer, 60-dim | ✅ Done |
| **v69 hardware run** — 66.9s, 6 recoveries, SYNLOCO-VE baseline established | ✅ Done |
| **v70 hardware run** — 55.1s + **88.5s**, ONNX VE active, hip penalty confirmed working | ✅ Done |
| **Sim-to-Real Fix: 57× Gyro Unit Scaling (v90)** — Converted raw degrees/s to radians/s in IMU driver | ✅ Done |
| **Sim-to-Real Fix: Unified Thigh & Calf Coordinates (v92, v100, v127)** — Positive forward commands, calibrated cubic calf mapping | ✅ Done |
| **Sim-to-Real Fix: Diagonal Offset Balancing & Prepos Freeze (v97, v101)** — Averaged diagonal offsets; froze CPG timer during prepos | ✅ Done |
| **Kinematics & Parity Sync (v112–v126)** — Synchronized trot period to 1.90s, removed unmodeled filters and lead constants | ✅ Done |
| **Roll Ablation & Interim Calf Ground Clamps (v129, v130)** — Tested `K_ROLL=0.0`; capped ground extension to 520 (ID 3/9) and 480 (ID 6/12) | ✅ Done |
| **Breakthrough Milestone: Straight-Line Stride (v131)** — Symmetrical rear calf clamping (ID 9 [470, 520], ID 12 [480, 530]); 50s continuous walking with zero recoveries, mean roll +2.5°, mean pitch -0.18°, mean yaw rate +0.014 rad/s | ✅ Done |
| **Isaac Lab Training Revision (Run 48, 2026-10-15)** — Decoupled forward/lateral velocity objectives, anti-circling symmetry penalties, distal foot-tip near-ground slip gate, calibrated anti-spin penalty with landing grace period | ✅ Done |
| **Sim-to-Real Kinematics Parity: BR Cubic Polynomial Fix** — Unified BR with FR cubic polynomial (linear slope 6.277 vs 0.695) to eliminate asymmetric right-rear stroke | ✅ Done |
| **Sim-to-Real Telemetry Parity: Neural VE Proxy Alignment** — Clamped hardware `lin_vel` to training proxy `[cmd_vx, 0, 0]` to eliminate ONNX normalizer saturation | ✅ Done |
| **Cadence & Roll Parity (1.25s / 0.80 Hz & K_roll=0.35)** — Aligned hardware launch defaults with training cadence and proportional roll compensation | ✅ Done |
| **RL Policy Fine-Tuning (model_1800.pt Resume)** — Resumed at `resume_start_iter=1800`, `pmtg_calf_amp_min=0.38 rad`, `rew_scale_thigh_lateral_asym=-8.0`, `rew_scale_foot_clearance=1.5`, `entropy_coef=0.06`, `desired_kl=0.013` | ✅ Done |
| **H2 Calibrated 2nd-Order Observer ($O_\text{cal}$)** — Bilinear discrete difference equations deployed to sim and ROS node | ✅ Done |
| **P2 Observer Parameter Reconciliation** — Validated Option B shared observer vs per-calf Option A across all 4 legs ($p=0.03125$) | ✅ Done |
| **P1 Step 0 Timing Characterization Sweep** — 480 physical step trials across all 12 servos ($t_{50\%} = 58.95\,\text{ms} + 0.350 \cdot D$) | ✅ Done |
| **Phase 2 Multi-Seed Retraining (16/16 runs)** — Full factorial matrix trained across 4 seeds in Isaac Lab | ✅ Done |
| **Phase 2 Pilot Hardware Trials (v154–v156)** — Exploratory pilot trials (superseded by 36-trial standardized protocol) | ✅ Done |
| **Multi-Seed Hardware Factorial Replication (36 Trials)** — Full factorial benchmark (3 arms $\times$ 4 seeds $\times$ 3 repeats) completed under standardized 20.0-s runway protocol; Table V & VI mathematically reconciled ($ddof=1$) | ✅ Done |
| **Stage 1 Omnidirectional Teleop & Stance Gate (`v157–v158`)** — Analytical CPG steering prior, bilateral observer mirroring, stationary stance gate, async JSONL logging ($<5\,\mu\text{s}$), and feedforward yaw trim | ✅ Done |
| **Stage 2A/2B High-Level LiDAR Navigation** — `pug_highlevel_controller.py` + `highlevel_nav_policy.onnx` (4 Hz neural, 48-dim obs, 3.5 m Oradar MS200 + 10 Hz safety reflexes & clear-corridor deadband) | ✅ Done |
| **Wi-Fi Offloaded 2D SLAM & Navigation ([`laptop_nav/`](laptop_nav/README.md) + `pug_wifi_bridge_robot.py`)** — Binary UDP sensor/cmd bridge, `12 m` hardware MS200 SLAM mapping (`slam_toolbox`), AMCL + A* navigation, hold-to-move deadman teleop, & Stage 2B RL disconnect/avoidance fallback | ✅ Done |
| **Asymmetric Rear-Swing + IMU `+90° CCW` + Yaw Stabilization (`v183–v192`)** — Deployed `arm1_omni_rear_swing_seed_2026` (`cb35c235`), fixed `_raw_imu_xy_to_ros(-y, x)`, `15 ms` ramp, closed-loop yaw control (`+1.36°` end yaw over 30s, 0 recoveries) | ✅ Done |
| **Post-Clamp Observer Feedback & Direct Neutral Engagement** — Added `_pwm_to_ctrl_angles()` (`~observer_use_post_clamp = True`), direct `stand.d6a` startup torque hold, and `yaw_trim = -0.0775` launch default | ✅ Done |
| **36-Trial Clamp-Bottleneck & 2-Link FK Audit** — Audited rear clamp pinning (`83.6%–85.8%`), $\|\Delta\mathrm{PWM}\|$ plateau (`−1.1%`), pre-clamp observer error (`3.43°–4.79°`), and rear FK compression (`2.51–2.54 cm -> 1.20–1.30 cm`) | ✅ Done |
| **Matched-Voltage Standing-Load & 8-Trial Counterbalanced ABBA Suite** — Quantified `in_air` vs. `on_ground_standing` Step-0 (`+27.65 ms` $t_{50\%}$) & 40-Hz lag (`+36.81 ± 21.32 ms`), plus unclipped Arm 3 vs. Arm 4 ABBA runway validation | ✅ Done |
| **M6 (Ablation study)** — Full hardware study (backlash, bandwidth, latency) to justify degradation hierarchy | 🔲 Next |
| **3-Cycle Four-Bar Linkage Backlash Bench Protocol (`scripts/mitigation/run_backlash_3cycle.py`)** — Multi-cycle hysteresis & pot deadband script | 🔄 Script ready / pending bench run |
| **M10 (Continuous tracking)** — Dense hysteresis loop plotting for four-bar linkages | 🔲 Next |
---

---

## Migration to Isaac Sim / Isaac Lab

> **Decision date:** 29 August 2026  
> **Status: Migration complete** — The CPG-RL architecture has been fully ported to Isaac Lab using a 16-dim PMTG MLP stack running at 20 Hz. MuJoCo training (`pug_env.py` + `pug_scene.xml`) remains in the repo as a legacy reference baseline.

After completing the MuJoCo-based training pipeline, the decision was made to migrate RL training to **NVIDIA Isaac Sim** running **Isaac Lab** as the RL framework. The physics backend and training infrastructure were swapped, and the policy was upgraded to an MLP architecture operating in a 16-dimensional absolute amplitude space.

### Why Isaac Sim over MuJoCo MJX (GPU-Accelerated MuJoCo)

Before committing to Isaac Sim, **MuJoCo XLA (MJX)** was trialled as a GPU-acceleration path for MuJoCo. MJX was rejected because it introduced more problems than it solved:

| Issue | MuJoCo MJX | Isaac Sim / Isaac Lab |
|---|---|---|
| **GPU env startup** | 2–40 min XLA JIT compile per session | Seconds — no JIT compilation |
| **Max env count (full fidelity)** | ~64 (OOM with full LiDAR + CPG) | Thousands — linear with VRAM |
| **LiDAR simulation** | Had to be mocked (stripped from XML) | Native RTX ray tracing, full 60-ray config |
| **API stability** | `jax.device_put_replicated` removed in JAX 0.4.30+ | Stable NVIDIA-maintained API |
| **CPG warmup** | Had to be removed from `reset()` to reduce compile time | Runs natively, no modification needed |
| **Physics rate** | Halved to `PHYS_HZ=200` to reduce XLA graph size | Full rate supported natively |
| **Contact model** | MuJoCo soft-constraint (same limitation as CPU MuJoCo) | PhysX 5 SDF solver — sharper contacts |
| **Actuator filter** | Manual `timeconst` approximation | `DCMotorActuator` — first-class config |
| **Maintenance risk** | Every JAX version bump could silently break the pipeline | NVIDIA-backed, stable release cycle |

> **In short:** MJX was a dead-end trial — getting it to compile required surgically degrading the environment (mocked LiDAR, stripped obstacles, halved physics rate, removed CPG warmup). These are not acceptable trade-offs for a production sim-to-real pipeline. Isaac Sim provides the same GPU parallelism without any of these compromises.

### Why We Switched from MuJoCo to Isaac Sim

#### 1. Physics Fidelity — Contact Model
For legged locomotion, **contact physics is the dominant source of the sim-to-real gap**. MuJoCo uses a soft-constraint model (complementarity formulation), which can produce foot-skating artefacts and non-physical bounce at high simulation rates. Isaac Sim uses **NVIDIA PhysX 5** with GPU-accelerated rigid body dynamics and a position-based Signed Distance Field (SDF) contact solver — producing sharper, more physical foot–ground interactions that transfer better to hardware.

#### 2. Native Massively-Parallel Environments — No Overhead
Isaac Lab provides **native GPU environment vectorization** (up to thousands of parallel environments on a single GPU) with no JIT compilation step. Each parallel environment is a full physics simulation; there is no graph unrolling and no compile-time graph size explosion. Training environments launch in **seconds**, at higher environment count and full sensor fidelity than any JAX-based GPU pipeline.

#### 3. First-Class URDF / USD Import Pipeline
Isaac Sim ingests the `isaac_sim_assets/pug.urdf` directly (already generated and validated). The URDF is automatically converted to **USD (Universal Scene Description)**, NVIDIA's native asset format. This gives us:
- Per-link physics material overrides
- USD-native articulation with full joint drive API
- Persistent asset caching — no per-run conversion overhead

#### 4. Built-In Domain Randomization (Isaac Lab `EventManager`)
Isaac Lab ships a production-grade domain randomization API (`EventManager`) with native support for:
- Per-episode mass, CoM, friction, and motor parameter randomization
- Actuator model randomization (PD gains, latency, gear ratio)
- Terrain and ground texture randomization

This replaces the custom DR code in `pug_env.py` with a declarative configuration, reducing maintenance burden and making DR ranges reproducible and auditable.

#### 5. Accurate RTX-Based LiDAR Simulation
The MS200 LiDAR on the ROSpug is the primary exteroceptive sensor for obstacle avoidance. Isaac Sim uses **RTX ray tracing** to simulate range sensors with physically correct reflectance and occlusion — far more realistic than MuJoCo's geometric rangefinder. This closes a major sensor sim-to-real gap for future obstacle-course phases.

#### 6. Actuator Dynamics — First-Order Filter Native Support
Isaac Lab's `ActuatorNet` / `DCMotorActuator` model natively applies the first-order low-pass filter required to replicate the HTS-30HS servo latency (τ = 0.029 s, derived from the 5.5 Hz Bode bandwidth). In MuJoCo, this was approximated via a manual `timeconst` attribute. In Isaac Lab, this is a first-class simulation feature with direct hardware-specification config.

### What Changed During Isaac Lab Migration

While the core CPG and RL algorithms remain, several key architectural simplifications were made during the migration to improve sim-to-real transfer:

| Component | Status |
|---|---|
| **CPG-RL Policy Architecture** | ✅ Unchanged — Coupled Hopf 12-oscillator CPG network |
| **Policy Network** | 🔄 **Changed** — Migrated to a feedforward MLP architecture for faster inference (~23 Hz) on the Jetson Nano. |
| **Action Space** | 🔄 **Changed (9D → 16D)** — Migrated to a 16-dim PMTG absolute amplitude space + dynamic offsets, eliminating the need for residual delta clipping. |
| **Gait Configuration** | 🔄 **Changed** — Walk oscillator removed. Trains exclusively on pure **Trot** to eliminate blend-state instability. |
| **Actuator Model** | 🔄 **Changed** — Simulation employs **ActuatorNetMLP** trained on Jetson telemetry, while hardware deployment supports both `nominal_1st_order` ($\tau = 0.04\,\text{s}$, default) and `calibrated_2nd_order` ($\omega_n = 22.492\,\text{rad/s}, \zeta = 0.889$) software observers with post-clamp PWM inversion (`~observer_use_post_clamp = True`). |
| **Observation Space** | 🔄 **Changed (53D → 60D)** — Expanded to 60 dimensions to accommodate the 16-dim previous action buffer. |
| **Reward Function Structure** | 🔄 **Updated (2026-10-23)** — Decoupled forward tracking ($X$) from lateral drift ($Y$), strengthened thigh lateral asymmetry penalty ($w=-8.0$), balanced diagonal trot sync ($w=-1.2$), boosted foot clearance reward ($w=+1.5$), and raised baseline swing amplitude (`pmtg_calf_amp_min=0.38 rad`). |

### Isaac Sim Import Quick Reference

```bash
# 1. Generate the physics-calibrated URDF asset

# 2. Isaac Sim import: File → Import → URDF
#    - Fix Base Link  : FALSE  (quadruped must be free-floating)
#    - Joint Drive    : Position
#    - Merge Meshes   : FALSE  (keep per-link collision shapes)

# 3. After import — set in USD Articulation properties:
#    - Actuator low-pass filter τ = 0.029 s  (5.5 Hz HW bandwidth)
#    - Joint damping  = 0.8 N·m·s/rad         (from pug_scene.xml default)
#    - Armature       = 0.002 kg·m²            (MuJoCo default)
```

> See `isaac_sim_assets/` for the pre-generated URDF and meshes. See the `Isaac Sim Export` section in `pug_rl/README.md` for the full regeneration workflow.

---

## Key Paper: Visual CPG-RL

> **"Visual CPG-RL: Learning Central Pattern Generators for Visually-Guided Legged Locomotion"**  
> Located at `papers/Visual CPG-RL: Learning Central Pattern Generators.pdf`

| Paper Finding | How We Applied It |
|---|---|
| **PMTG architecture**: RL policy modulates CPG setpoints rather than raw joint angles | 16-dim action space directly commands absolute amplitudes (thigh, calf), signed hip modulations, and dynamic offsets on the Hopf CPG prior (migrated from legacy 8-dim residual deltas) |
| **Residual action formulation**: policy outputs *deltas* on CPG parameters | Migrated to bounded absolute amplitude control (`[0.06, 0.35]` thigh, `[0.38, 0.46]` front / `[0.38, 0.75]` rear calf, `[-0.20, 0.20]` hip, `[0.0, 0.20]` thigh offset) to prevent delta saturation |
| **MLP policy is competitive and latency-robust** for flat-terrain locomotion | `MlpPolicy` in `train_ppo.py` — MLP baseline phases 2–8 |
| **LSTM policy has better energy efficiency and velocity tracking** | `MlpLstmPolicy` in `train_lstm.py` — LSTM(512)→FC(256)→FC(128), `DummyVecEnv` |
| **LSTM is catastrophically sensitive to latency distribution shift** | `DR_LATENCY_RANGE` locked to empirical 17–31 ms; never widen arbitrarily |
| **CPG warm-start**: initialising from a working CPG prior prevents degenerate standing solutions | Training starts from a working Trot CPG |
| **Reward shaping**: exponential velocity tracking (`exp(-err²/σ)`) is smoother than L2 in early training | `r_lin = exp(-‖err‖² / 0.15)` — σ tuned per phase |

---

## 🧪 Experimental Protocol Suite (`scripts/`)

To support empirical evaluation for the RSS 2027 paper without investigator bias, all validation, benchmarking, mitigation-suite acquisition, telemetry auditing, figure generation, and hypothesis-testing workflows are automated into portable scripts in [`scripts/`](scripts/README.md).

### Design & Portability Rules
- **No Hardcoded Paths**: Every script dynamically resolves `SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))` and stores its outputs, logs, JSON manifests, and plots directly in `scripts/` (or `data/mitigation_suite/`) by default (with optional `--out-dir` / `--data-dir` CLI overrides).
- **Zero-Installation Cross-Platform Execution**: Candidate SDK paths are dynamically queried (`../src/pug_driver/...` or `~/pug/src/...`) so scripts run identically on the host PC or directly on the robot Jetson Nano.
- **Direct Dual-Network Connectivity**:
  - Host PC Ethernet (`enp4s0`): Dedicated campus internet gateway.
  - Host PC Wi-Fi (`wlo1`): Direct connection to robot hotspot (`192.168.149.1`), enabling direct passwordless SSH (`ssh hiwonder@192.168.149.1`).

### Experimental Manifest

| Script | Purpose | Execution Mode | Output Artifacts |
|---|---|---|---|
| [`validate_optical_vs_readback.py`](scripts/benchmarks/validate_optical_vs_readback.py) | 1-time 20s live webcam validation of 3rd-order linkage polynomial vs external ArUco markers. | Host PC (Live USB Camera) | `optical_vs_readback_validation.json`<br>`optical_vs_readback_validation.png` |
| [`h1_hw_benchmark.py`](scripts/benchmarks/h1_hw_benchmark.py) | Executes matched profiles at 20 Hz with 40 Hz single-servo serial readbacks, dedicated BR cubic polynomial fit, and STM32 battery voltage readback. | Robot / SSH (`/dev/rrc`) | `h1_hw_*.jsonl` |
| [`h1_sim_benchmark.py`](scripts/benchmarks/h1_sim_benchmark.py) | Executes matched 11 profiles in Isaac Lab simulation (120 Hz PhysX, 25-50ms latency ring buffer). | Dev PC (Isaac Lab / Mock) | `h1_sim_*.jsonl` |
| [`h1_compare_and_test.py`](scripts/benchmarks/h1_compare_and_test.py) | 120 Hz continuous cross-correlation with parabolic peak fit; TOST equivalence test ($\pm 15\text{ ms}$). | Dev PC (Python / SciPy) | `h1_tost_statistical_results.json`<br>`h1_sim_vs_hw_comparison.png` |
| [`h2_calibrate_observer.py`](scripts/benchmarks/h2_calibrate_observer.py) | 5-fold cross-validation across Models A–C on calibration set; selects & freezes winning Model C ($\omega_n=22.492$, $\zeta=0.889$). | Dev PC (Python / SciPy) | [`scripts/results/h2/calibrated_observer_params.json`](scripts/results/h2/calibrated_observer_params.json)<br>[`h2_cross_validation_selection.png`](scripts/results/h2/h2_cross_validation_selection.png) |
| [`h2_evaluate_held_out.py`](scripts/benchmarks/h2_evaluate_held_out.py) | Single-pass evaluation of frozen observer on held-out test data vs nominal & randomized baselines (**H2 Verified, $p=0.03125$**). | Dev PC (Python / SciPy) | [`scripts/results/h2/h2_held_out_evaluation_results.json`](scripts/results/h2/h2_held_out_evaluation_results.json)<br>[`h2_held_out_evaluation.png`](scripts/results/h2/h2_held_out_evaluation.png) |
| [`h3_trial_manager.py`](scripts/benchmarks/h3_trial_manager.py) | Interactive headless trial manager for 12 walking trials (3 min walking / 9 min total session time). | Host / Robot over SSH | `h3_locomotion_trials.jsonl` |
| [`h3_statistical_analysis.py`](scripts/benchmarks/h3_statistical_analysis.py) | Full $2 \times 2$ factorial ANCOVA partialing out battery voltage decay as a continuous covariate. | Dev PC (Python / SciPy) | `h3_ancova_statistical_report.json`<br>`h3_locomotion_factorial_results.png` |
| [`audit_paper_telemetry.py`](scripts/paper/audit_paper_telemetry.py) | Re-audits the 36-trial dataset for calf clamp pinning, $\|\Delta\mathrm{PWM}\|$ plateaus, observer-vs.-post-clamp MAE, and 2-link planar FK foot loops, and renders Figs. 0 & 5. | Dev PC (Python / NumPy) | [`scripts/results/paper_telemetry_audit.json`](scripts/results/paper_telemetry_audit.json)<br>`../paper/figures/fig0_*.pdf`, `fig5_*.pdf` |
| [`generate_paper_figures.py`](scripts/paper/generate_paper_figures.py) | Generates publication vector PDFs and 300-DPI PNGs for Step 0, H1 cross-domain lag, observer decomposition, and the 36-trial benchmark. | Dev PC (Python / Matplotlib) | `../paper/figures/` |
| [`run_matched_voltage_suite.py`](scripts/mitigation/run_matched_voltage_suite.py) | Acquires matched-voltage `in_air` (unloaded) and `on_ground_standing` Step-0 ($D=50\text{ ms}$) + 20/40-Hz wave telemetry across all 4 calves. | Robot / SSH (`/dev/rrc`) | `data/mitigation_suite/{in_air,on_ground_standing}/` |
| [`analyze_mitigation_suite.py`](scripts/mitigation/analyze_mitigation_suite.py) | Compares unloaded vs. standing-load $t_\text{first}$, $t_{50\%}$, periodic 40-Hz lag shift, and nominal/shifted observer MAE. | Dev PC (Python / SciPy) | [`data/mitigation_suite/matched_voltage_summary.json`](data/mitigation_suite/matched_voltage_summary.json) |
| [`run_trial_on_robot.sh`](scripts/mitigation/run_trial_on_robot.sh) | Launches standardized hardware runway trials (`arm`, `seed`, `trial`, `observer_type`, `duration`) with explicit ONNX pair activation and unclipped ABBA overrides. | Robot / SSH (ROS Melodic) | `~/pug_rl_logs/*.jsonl` $\to$ `data/mitigation_suite/runway_abba/` |
| [`analyze_runway_abba.py`](scripts/mitigation/analyze_runway_abba.py) | Evaluates counterbalanced 8-trial Arm 3 vs. Arm 4 ABBA runway telemetry (steps 61–400 FK, post-clamp MAE, paired $t$-tests). | Dev PC (Python / SciPy) | [`data/mitigation_suite/runway_abba_summary.json`](data/mitigation_suite/runway_abba_summary.json) |
| [`run_backlash_3cycle.py`](scripts/mitigation/run_backlash_3cycle.py) | Measures 3-cycle pushrod linkage hysteresis and internal servo potentiometer deadband across 5 PWM setpoints per calf. | Robot / SSH + Operator | Backlash repeatability log (JSONL, pending bench run) |

For complete pre-flight instructions, dependency checks, and command lines, see [`scripts/README.md`](scripts/README.md).

---

## Hardware Deployment Logs & Analysis

> **Note**: Due to the massive scale of our sim-to-real debugging process (over 190 physical iterations plus 44 structured runway trials), the detailed hardware run logs and root-cause analyses have been moved to a dedicated log directory to preserve them for research and paper writing.

**[View Detailed Hardware Logs & Analysis (v3 to v192)](hardware_run_log/README.md)**

| Run | Quick link | Highlight |
|-----|-----------|----------|
| v69 | [README](hardware_run_log/v69/README.md) | 66.9s, 6 recoveries, pre-VE baseline |
| v70 RUN2 | [Analysis](hardware_run_log/v70/v70_log_analysis.md) | 88.5s, 7 recoveries — historical best before kinematics overhaul |
| v127 | [Video](hardware_run_log/v127_cpg_only/2026-10-12.mp4) | Open-loop diagnostic validating unified forward coordinate semantics |
| v128 | [Log](hardware_run_log/v128/pug_rl_20230302_210339.jsonl) | RL policy evaluation with unified coordinates; isolated BR knee contact |
| v130 | [Log](hardware_run_log/v130/pug_rl_20230302_210134.jsonl) | 60.1s continuous; zero recoveries, verified ground-extension clamping |
| **v131** | [Log](hardware_run_log/v131/pug_rl_20230302_210341.jsonl) | **Breakthrough straight-line stride:** 49.7s continuous, 0 recoveries, roll +2.50°, pitch -0.18°, yaw rate +0.014 rad/s (~0.8°/s) |
| **v132** | [Log](hardware_run_log/v132/pug_rl_20230302_210138.jsonl) | **69.1s continuous run:** Fresh Run 48 policy evaluation; near-zero yaw drift (+0.0057 rad/s); isolated 2-leg diagonal tilt under slow 1.90s period; updated node to 1.00s cadence |
| **v133** | [Log](hardware_run_log/v133/pug_rl_20230302_211606.jsonl) | 50.0s run: Rear calf ground-extension saturation analysis; identified 66% stance saturation |
| **v134** | [Log](hardware_run_log/v134/pug_rl_20230302_210234.jsonl) | 45.0s run: CPG omega scale sweep ($\omega=0.9$) |
| **v135** | [Log (0.8)](hardware_run_log/v135/omega_0.8.jsonl) / [Log (1.0)](hardware_run_log/v135/omega_1.0.jsonl) | 64.7s / 39.4s frequency scaling comparative runs |
| **v136** | [Log](hardware_run_log/v136/pug_rl_20230302_210401.jsonl) | **60.3s continuous run:** 0 recoveries; duty factor 0.60 validation; timing baseline archived |
| **v137** | [Log](hardware_run_log/v137/pug_rl_20230302_210348.jsonl) | **59.1s continuous run:** 0 recoveries; 0% rear stance saturation with [470, 540] & [460, 530] clamps; 0% thigh saturation; straight heading (-0.067°/s drift) |
| **v138** | [README](hardware_run_log/v138/README.md) | New model deploy: 2x forward speed ($v_x = 0.183\text{ m/s}$); identified $+1.48^\circ/\text{s}$ left drift under $+6.9^\circ$ roll lean |
| **v139** | [README](hardware_run_log/v139/README.md) | Roll gain sweep ($k_\text{roll}=0.15/0.25$); isolated zero-drift equilibrium at $0.08$ and rear swing knee ground strikes |
| **v140** | [README](hardware_run_log/v140/README.md) | Rear calf swing lift safety clamping (`BR 470`, `BL 530`); eliminated knee strikes |
| **v141** | [README](hardware_run_log/v141/README.md) | Intermediate roll gain validation ($k_\text{roll}=0.20$); observed rightward over-correction |
| **v142** | [README](hardware_run_log/v142/README.md) | Near-equilibrium roll gain test ($k_\text{roll}=0.10$); stabilized diagonal support |
| **v143** | [README](hardware_run_log/v143/README.md) | **Straight-line tracking:** $k_\text{roll}=0.40$ reduced yaw drift to $+0.0118\text{ rad/s}$ ($+0.68^\circ/\text{s}$, $R = 15.7\text{ m}$) |
| **v144** | [README](hardware_run_log/v144/README.md) | Repeatability validation at $k_\text{roll}=0.40$; verified lateral stance margin |
| **v145** | [README](hardware_run_log/v145/README.md) | Zero-roll ablation ($k_\text{roll}=0.0$); confirmed native left drift ($+1.83^\circ/\text{s}$) with neutral hips |
| **v146** | [README](hardware_run_log/v146/README.md) | 38.4s run; active hip roll compensation reduced net drift by $26\%$ to $+1.35^\circ/\text{s}$ |
| **v147** | [README](hardware_run_log/v147/README.md) | Measured uncompensated native left drift ($+2.85^\circ/\text{s}$) driven by diagonal thigh drive disparity (BL $+29.0$ vs BR $+15.9$) |
| **v148** | [README](hardware_run_log/v148/README.md) | Diagnosed left-leg reactive thigh steering polarity inversion that reinforced leftward turning moment |
| **v149** | [README](hardware_run_log/v149/README.md) | Corrected polarity sweep ($k_\text{yaw}=0.40/0.80$); cut drift by up to $39\%$ ($+1.61^\circ/\text{s}$) to clamp saturation plateau |
| **v150** | [README](hardware_run_log/v150/README.md) | Evaluated EMA LPF ($\alpha=0.10$) and deadband on gyro Z; established rejection of layered control complexity |
| **v151** | [README](hardware_run_log/v151/README.md) | Aggressive parameter sweep ($v_x=0.25$, $d_f=0.65$); diagnosed foot-slamming and height tilt; resolved via $[495, 505]\text{ PWM}$ calf ground clamps |
| **v152** | [README](hardware_run_log/v152/README.md) | **Attitude stabilized:** Roll lean cut to +4.13°, pitch variance cut by 61%, yaw drift reduced 65% to +1.00°/s; isolated FR foot slam to right tilt and unconstrained FR lift |
| **v154** | [README](hardware_run_log/v154_arm2_seed_101_arm1/README.md) | **Phase 2 Baseline (Arm 1):** 30.4s runway trial; 0 falls; Roll RMS 4.63°, Pitch RMS 1.92°, Yaw drift 1.23°/s |
| **v155** | [README](hardware_run_log/v155_arm2_seed_101_arm4/README.md) | **Phase 2 Matched Treatment (Arm 4):** 30.4s runway trial; 0 falls; Roll RMS 4.20° (vs 4.63° nominal baseline), Peak roll 7.52° (vs 7.96°), Pitch RMS 1.87°, Yaw drift 3.55°/s (vs 1.23°/s nominal). Single exploratory run; elevated yaw drift indicates unmodeled directional dynamics requiring multi-seed replication. |
| **v156** | [README](hardware_run_log/v156_arm2_seed_101_arm3/README.md) | **Phase 2 Cross-Observer Diagnostic (Arm 3):** Paired v156a (mismatched 2nd-order obs) vs v156b (matched 1st-order obs). **Confounded pilot run:** Manual repositioning during continuous IMU logging confounded attitude metrics; superseded by standardized 20.0-s runway campaign. |
| **36-Trial Campaign** | [Data](data/from_robot_raw/) | **Multi-Seed Factorial Benchmark (36 trials total, N=12/arm):** 4 seeds (42, 101, 2026, 31415) $\times$ 3 repeated executions on 5.0m rubber runway; 0 falls; standardized 20.0s protocol. Resolves previous pilot run confounders (v156 manual handling). Arm 4 reduces action rate by 29.3% vs Arm 3 ($0.487$ vs $0.689$) with elevated heading drift ($3.05^\circ$/s vs $2.18^\circ$/s). Tables V & VI mathematically reconciled ($ddof=1$). |
| **v157** | [Log](hardware_run_log/v157_dynamic_key/) | **Stage 1 Dynamic Omnidirectional Teleoperation:** Full omnidirectional validation (Pivot Left $+0.32\text{ rad/s}$, Pivot Right $-0.24\text{ rad/s}$, Arc Left $+0.31\text{ rad/s}$, Arc Right $-0.21\text{ rad/s}$, Forward Trot $0.20\text{ m/s}$); validated stationary stance gate (zero neutral calf pumping) and bilateral joint observer parity; verified async JSON logging ($<5\ \mu\text{s}$ queue latency, $9.9\text{ ms}$ loop execution). |
| **v158** | [Log](hardware_run_log/v158_dynamic_key/) | **Feedforward Steering Trim Calibration:** Evaluated forward-scaled yaw trim (`-0.06`, `-0.08`, `-0.10`) on 5.0m rubber runway; `yaw_trim = -0.10` eliminated natural CCW chassis bias, reducing drift from $+1.18^\circ/\text{s}$ to $-0.51^\circ/\text{s}$ ($-0.0089\text{ rad/s}$ net $\omega_z$, visually straight); established as production default in `pug_rl_hw.launch`. |
| **v159–v182** | [v160](hardware_run_log/v160_high_level_control/) / [v179](hardware_run_log/v179/) | **Stage 2B High-Level LiDAR Nav & Cadence Sweeps:** Deployed `highlevel_nav_policy.onnx` (`pug_highlevel_controller.py`, clear-corridor deadband filter in `v171–v178`, 0 recoveries) and swept front/rear calf scales & trot periods (`v179–v182`) before asymmetric rear-swing retraining. |
| **v183** | [README](hardware_run_log/v183/README.md) | **Asymmetric Rear-Swing Initial Deploy (`trial1`, `cb35c235`):** 19.5s (389 steps); exposed phantom $+12.56^\circ$ roll lean & hip saturation (`515/517/485/482`) traced to $+90^\circ$ CCW IMU XY axis swap. |
| **v184–v185** | [v184](hardware_run_log/v184_imu_fix_pre_checks/README.md) / [v185](hardware_run_log/v185_imu_90ccw_fix_baseline/README.md) | **IMU `+90° CCW` Rotation & `15 ms` Move-Time Fix (`trial99–101`):** `_raw_imu_xy_to_ros(-y, x)` eliminated roll bias (`-0.06°`, hips `~498–500`); exposed `-13.52°` pitch squat and `8.07°` roll std at duty `0.60`. |
| **v186–v189** | [v187](hardware_run_log/v187_duty_0.66_rear_swing_0.28/README.md) / [v189](hardware_run_log/v189_balanced_trims_margin12/README.md) | **Gait Shaping & Trim Calibration (`trial102–105`):** Set `trot_duty_factor=0.66`, `calf_scale_rear=0.72`, `calf_swing_limit_rear=0.28`, `calf_stance_pwm_margin=12.0` (`536/464`), `thigh_offset_trim_front/rear=-0.10/-0.16`; cut roll std to `2.76°` and pitch to `-4.42°` (30s pre-yaw baseline `v190/trial106`: roll `+1.88° ± 2.77°`, pitch `-2.59° ± 2.35°`, yaw drift `+52.35°`). |
| **v191–v192** | [v192](hardware_run_log/v192_verified_30s_yaw_trim_0.07/README.md) | **Verified 30s Straight-Line Production Baseline (`trial108`, `600` steps):** Startup Z-gyro calibration + stand-up yaw lock + closed-loop heading/rate controller (`yaw_trim=-0.07`, `k_yaw_heading=0.80`, `k_yaw_rate=0.40`): **`yaw = +1.66° ± 1.68°` (end `+1.36°`), `roll = -0.22° ± 2.75°`, `pitch = -3.01° ± 2.38°`**, `50.00 ms` loop dt, `0.00%` action saturation, 0 recoveries. |
| **Mitigation & ABBA Suite** | [Load](data/mitigation_suite/matched_voltage_summary.json) / [ABBA](data/mitigation_suite/runway_abba_summary.json) | **Post-Audit Mitigation Suite (Nov 2026):** Quantified matched-voltage standing load vs. unloaded dynamics (`+27.65 ms` Step-0 $t_{50\%}$, `+36.81 ± 21.32 ms` 40-Hz lag) and executed 8 counterbalanced ABBA trials (`arm3` vs `arm4`, $N=4$ seeds, unclipped rear swings, `~observer_use_post_clamp=True`, matched voltage $p=0.566$). |

The table above (`Hardware Run Log Analysis`) contains a high-level summary of the critical milestones.

## Key References

| Resource | Purpose |
|---|---|
| Visual CPG-RL (in `papers/`) | PMTG architecture, LSTM latency findings, reward shaping |
| **SYNLOCO** (in `papers/`) | CPG + RL hybrid locomotion framework; basis for SYNLOCO-VE |
| **SYNLOCO-VE** (in `papers/`) | Neural velocity estimator architecture (3-layer MLP, ELU, Section 4.2) |
| Su et al. 2024 — *Drones 8, 323* | Coupled Hopf oscillator concept adapted for 12-oscillator quadruped leg-phase network |
| **Gait characterisation and classification in horses** (`papers/`) | Biomechanical ground truth: duty factor decays dynamically with speed |
| Sprowitz et al. — *Oncilla Robot* (Frontiers 2018) | AA-amp and ASL turning strategies |
| Bellegarda & Ijspeert 2022 — *IEEE RA-L* | PMTG: RL modulating CPG oscillator setpoints directly |

---

## TODO & Cross-Checks

- **[ ] RSS Paper Hardware Instrumentation Upgrades (`q(t)` Output-Link Encoder & Ground-Truth Runway Tracking):**
  To upgrade Table I (`q(t)` and `\dot{q}(t)` from *"Not measured / No"* to *"Recorded / Yes"*) and Section IV-F (external ground-truth forward velocity, lateral drift, and heading validation) in [`diagnosing_and_mitigating_sim_to_real_failures_in_low_cost_servo_actuated_quadruped_locomotion.tex`](../paper/diagnosing_and_mitigating_sim_to_real_failures_in_low_cost_servo_actuated_quadruped_locomotion.tex) without tapping the internal half-duplex servo bus or opening the sealed internal battery compartment:
  1. **[ ] True Mechanical Output-Link Joint Angle $q(t)$ & Velocity $\dot{q}(t)$ (`AS5600` 12-Bit Contactless Magnetic Encoder):**
     - *Hardware to acquire:* $2\times$ **`AS5600` (or `AS5048A`) 12-bit contactless magnetic encoder breakout modules** with **diametrically magnetized** $6\,\text{mm} \times 2.5\,\text{mm}$ neodymium magnets (plus optional ESP32 / Arduino Nano for dedicated 500–1000 Hz USB serial logging, or wired directly to the Jetson Nano 40-pin I2C header).
     - *Mounting:* Glue the $6\,\text{mm}$ diametrically magnetized magnet onto the physical four-bar output pivot of `FL_calf` (ID 6) and the outlier `BR_calf` (ID 9), and fix the `AS5600` PCB $1\text{--}2\,\text{mm}$ above the magnet on the thigh link. Synchronize with a single Jetson GPIO trigger pulse at command dispatch.
     - *Paper upgrades enabled:*
       - Flips **Table I** rows for $q(t)$ (true mechanical output-link angle) and $\dot{q}(t)$ (true joint velocity) from *"Not measured / No"* to *"Recorded / Yes"* by simultaneously logging command $u(t)$, software observer $\tilde{q}(t)$, internal servo potentiometer register $\hat{q}(t)$, and true four-bar output-link angle $q(t)$ at 500–1000 Hz.
       - Quantifies dynamic four-bar linkage backlash, hysteresis, and stance-load deflection during closed-loop walking on `FL_calf` vs. `BR_calf` (Section IV-C / IV-E / V-A).
       - Measures exact end-to-end physical motion onset latency ($u(t)$ dispatch $\to$ first physical movement of $q(t)$) at $1\text{--}2\,\text{ms}$ resolution without probing the half-duplex UART wire.
  2. **[ ] External Ground-Truth Runway Trajectory & Velocity Tracking (Realme 9 5G Speed Edition + AprilTags):**
     - *Hardware setup:* **Realme 9 5G Speed Edition** (supports **1080p @ 60 fps** and **1080p @ 120 fps Slow-Mo**, $8.33\,\text{ms}$/frame) mounted on a rigid tripod overlooking the 5.0-m runway + printed **`tag36h11` AprilTags**.
     - *Calibration & recording rules:*
       - Tape **Tag 0** flat on top of the ROSpug torso (6-DoF robot pose: $x(t), y(t), \psi_{\text{gt}}(t)$) and **Tag 1 & Tag 2** on the floor at $0.0\,\text{m}$ and $4.0\,\text{m}$ as an exact metric scale reference.
       - Record at **1080p @ 60 fps** (or 120 fps) with **Electronic Image Stabilization (EIS) OFF** and **locked focus/exposure** to prevent rolling-shutter/EIS warping of tag corners.
       - Extract exact frame Presentation Timestamps (`CAP_PROP_POS_MSEC` / `ffprobe` PTS) in Python (`pupil-apriltags` + `opencv`) rather than assuming constant $1/60\,\text{s}$ intervals to handle Android Variable Frame Rate (VFR) encoding.
     - *Paper upgrades enabled:*
       - Measures ground-truth forward speed $\bar{v}_x$ (verifying $0.20\,\text{m/s}$ tracking across Arms 1, 3, and 4) and true forward distance traveled over the 20.0-s protocol.
       - Measures lateral path deviation $y(t)$ in meters and ground-truth heading $\psi_{\text{gt}}(t)$, validating onboard IMU gyro integration against foot-impact vibration artifacts (Section IV-F).

- **High-Level LiDAR + IMU Navigation & Heading Control:**
  - **Stage 2A (Current Implementation - Classical Reactive + IMU Heading Lock):**
    Implements a 10 Hz non-preemptive ROS perception and heading controller ([`src/pug_bringup/scripts/pug_highlevel_controller.py`](src/pug_bringup/scripts/pug_highlevel_controller.py), launched via [`pug_highlevel_nav.launch`](src/pug_bringup/launch/pug_highlevel_nav.launch)) interfacing with the stock Oradar MS200 LiDAR (`/scan`) and hardware IMU (`/pug/imu/data` from `pug_rl_node.py`).
    - *Closed-Loop Heading Lock:* Discrete PID ($K_p = 1.5, K_d = 0.15$) continuously counteracts mechanical crabbing / asymmetrical foot traction to enforce strict straight-line or diagonal trajectories.
    - *5-Sector Clearance Evaluation:* Modulates forward velocity ($v_x \in [0.0, 0.28]\text{ m/s}$), applies dynamic side-stepping crabbing ($v_y \in [-0.08, 0.08]\text{ m/s}$), and executes in-place pivot maneuvers ($\omega_z \in [-0.45, 0.45]\text{ rad/s}$) when obstacles are within $0.28\text{ m}$.
    - *Dynamic Beam Pitch/Roll Tilt Filtering:* Rejects ground-plane floor strikes caused by dynamic quadruped body swaying.
  - **[x] Stage 2B: Learned End-to-End High-Level RL Navigator (Implemented & Hardware-Deployed):**
    Hierarchical learned policy trained in NVIDIA Isaac Lab and deployed via `highlevel_nav_policy.onnx` in [`src/pug_bringup/scripts/pug_highlevel_controller.py`](src/pug_bringup/scripts/pug_highlevel_controller.py) / [`pug_highlevel_nav.launch`](src/pug_bringup/launch/pug_highlevel_nav.launch):
    - *Architecture:* High-level ONNX policy evaluates at **4 Hz** (`~neural_hz = 4.0`) with **10 Hz** (`~rate_hz = 10.0`) hard LiDAR safety reflexes (`clearance_dist = 0.65 m`, `stop_dist = 0.22 m`) and clear-corridor deadband suppression (`neural_clear_dist = 0.65`, `neural_clear_vy_deadband = 0.08`, `neural_clear_yaw_deadband = 0.25`), stepping the frozen Stage 1 low-level omnidirectional policy (`exported/policy.onnx`) at 20 Hz.
    - *Observation Space (**48 dims**):* 36 min-pooled 2D LiDAR sectors across $[-100^\circ, +100^\circ]$ (`~lidar_max_dist = 3.5 m`) + goal/heading + IMU roll/pitch/yaw-rate + command history.
    - *Action Space (3 dims):* $[v_x, v_y, \omega_z]$ velocity setpoints bounded in `pug_highlevel_nav.launch` to $[0.0, 0.22] \times [-0.08, 0.08] \times [-0.35, 0.35]$.
    - *Objective:* Autonomous navigation and obstacle avoidance without manual heuristics (`mode:=neural`).

- **Hardware Deployment Comparative Evaluation: Commanded Velocity Proxy vs. Learned Neural VE:**
  Conduct paired hardware runway locomotion trials comparing:
  1. *Current Baseline (`use_learned_ve:=false`)*: Active commanded forward velocity proxy (`_update_velocity()` sets `lin_vel = [cmd_vx, 0.0, 0.0]`), maintaining exact parity with Isaac Lab training observation distributions.
  2. *Learned Neural VE (`use_learned_ve:=true`)*: Evaluates the trained ONNX SYNLOCO-VE model over the 50-step (2.5 s) proprioceptive history window (`obs[6:60]`) with EMA smoothing ($\alpha = 0.40$).
  - *Metrics to evaluate:* Forward runway tracking accuracy, lateral crabbing drift, roll/pitch attitude stability, and robustness against unmodeled hardware sensor noise or IMU vibration artifacts.

- **Simulation Actuator Model & 36-Trial Hardware Benchmark (Completed):**
  The latency mitigation matrix is fully evaluated in Isaac Lab (16 multi-seed training runs) and on physical hardware (36-trial benchmark across seeds 42, 101, 2026, 31415 $\times$ 3 repeats):
  - **Simulation Straight Yaw Rate vs Hardware Heading Drift:** In simulation, straight yaw rate ($0.2083\text{ rad/s} \approx 11.9^\circ/\text{s}$) measures instantaneous rotational velocity chatter during straight-line walking commands, whereas hardware yaw drift ($2.07^\circ/\text{s}$ to $3.05^\circ/\text{s}$) measures net cumulative heading drift over the physical runway. They are physically distinct metrics.
  - In simulation, Arm 4 consistently achieves the lowest instantaneous straight yaw rate ($0.2083 \pm 0.0130\text{ rad/s}$ vs $0.2299 \pm 0.0058\text{ rad/s}$ for baseline control Arm 1, a 9.4% reduction).
  - In physical hardware locomotion (36 trials, 400 steps each), under the matched 50-ms delay condition, Arm 4 reduces action rate by 29.3% ($0.487 \pm 0.067$ vs $0.689 \pm 0.135$; seed level $p=0.064$), but exhibits 39.9% higher heading drift rate ($3.05 \pm 0.85^\circ$/s vs $2.18 \pm 0.61^\circ$/s) and 8.6% higher Roll RMS ($3.15 \pm 0.68^\circ$ vs $2.90 \pm 0.88^\circ$).
  - With $N=4$ seeds, seed-level tests did not detect statistically significant attitude differences between configurations (paired $p > 0.05$); the primary finding is the hierarchical variance structure, where observed between-seed-mean variation exceeds pooled within-checkpoint trial variability across all three configurations.
  - All 36 raw JSONL logs are organized in `data/from_robot_raw/`.

- **Hysteretic Backlash Measurement Validation (Test 13 + Multi-Cycle Repeatability Script):**
  Cross-check and explicitly document the methodology for the 3–5° of measured deadband on the calf output links for the research paper:
  - *Measurement Procedure:* During hardware characterization (Test 13), a digital clinometer was physically mounted to all four calf output links (the foot/knee segment). The servos were swept across their full operational range in increments of 50 PWM. The true physical angle was recorded while sweeping in the "forward" direction (e.g., 300 → 700 PWM), and then recorded again while sweeping in the "reverse" direction (700 → 300 PWM).
  - *Result:* Arriving at the exact same PWM command from opposite directions resulted in physical angles that differed by **3 to 5 degrees (0.052 to 0.087 rad)**. This proved that the hysteretic deadband was entirely isolated to the physical four-bar linkage mechanism (pivot pins, plastic mounts, and the 9cm pushrod) and not the internal servo gears (which have $<0.1^\circ$ of internal slop).
  - *Automated Multi-Cycle Repeatability Protocol ([`scripts/mitigation/run_backlash_3cycle.py`](scripts/mitigation/run_backlash_3cycle.py)):* Holds all 12 servos in neutral posture on the bench and steps each target calf through 5 PWM setpoints across 3 full ascending/descending cycles, logging internal servo potentiometer readback (`read_pwm`) alongside external clinometer angles (`output_deg`) to quantify mean ± SD hysteresis and pot deadband (pending bench execution).

- **[x] Hardware Locomotion Diagnostic & Telemetry Improvements (Adapted from [`2312.06365v4.pdf`](papers/2312.06365v4.pdf) — Implemented):**
  1. **2-Link Planar FK Foot-Trajectory Reconstruction (`Sec 2.1 FK` + `Sec 3.2`):**
     - Implemented in [`scripts/paper/audit_paper_telemetry.py`](scripts/paper/audit_paper_telemetry.py) and [`scripts/mitigation/analyze_runway_abba.py`](scripts/mitigation/analyze_runway_abba.py) using calibrated geometry (`0.0830 m` thigh link offset in [`src/pug_description/urdf/pug.urdf.xacro`](src/pug_description/urdf/pug.urdf.xacro), `0.0945 m` calf/foot tip length, and per-leg cubic LUTs), exposing pre- vs. post-clamp vertical foot excursion (`2.51–2.54 cm -> 1.20–1.30 cm` under legacy rear clamps; recovered to `2.55–2.63 cm` in ABBA).
  2. **Explicit Reachability & Four-Bar Saturation Margin Audit (`Sec 2.4` `math_error_handler` / `angle_range_limiter`):**
     - Implemented in [`scripts/paper/audit_paper_telemetry.py`](scripts/paper/audit_paper_telemetry.py) and [`scripts/mitigation/analyze_runway_abba.py`](scripts/mitigation/analyze_runway_abba.py), quantifying clamp pinning percentages (`83.6%–85.8%` legacy rear -> `55.96%–56.62%` ABBA) and observer-vs.-post-clamp MAE (`3.43°–4.79°` pre-fix vs. `1.14°–2.52°` with `~observer_use_post_clamp = True`).
  3. **Microstep Granularity & Interpolation Audit (`Sec 3.3`: `0.1°` vs `1.0°`):**
     - Audited per-tick `|ΔPWM|` plateaus (`76.7%–78.4%` rear `|ΔPWM| <= 1`) in [`scripts/paper/audit_paper_telemetry.py`](scripts/paper/audit_paper_telemetry.py) / [`scripts/mitigation/analyze_runway_abba.py`](scripts/mitigation/analyze_runway_abba.py), and reduced servo move ramp in [`src/pug_bringup/scripts/pug_rl_node.py`](src/pug_bringup/scripts/pug_rl_node.py) to `bus_servo_set_position(min(0.015, self._dt), cmd_list)` (`15 ms`).

---

## 🔬 RSS 2027 Scientific Scope & Data Audit Alignment

In alignment with the [RSS 2027 Hardware-Data Audit](../paper/RSS_2027_HARDWARE_DATA_AUDIT.md) and [Missing Data Checklist](DATA/MISSING_DATA.md), the project strictly distinguishes empirical hardware measurements from unverified causal sim-to-real claims:

1. **Refocused Scientific Scope:**
   The paper (*"Diagnosing and Characterizing Actuator Latency and Estimation Mismatch in Low-Cost Servo-Actuated Quadruped Locomotion"*) is structured around a **hardware-grounded characterization of real-time control timing, four-bar linkage transmission, and serial-bus actuation mismatches**. RL training components (Hopf CPG, PMTG action bounding, and reward design) provide the operational context for deployment rather than an unsubstantiated causal ablation claim.

2. **Loop Timing & CPG Phase Reproducibility:**
   - Evaluated using monotonic timestamps via `DATA/analyze_hardware_log_timing.py`.
   - In deployment runs v136 and v137 (20 Hz target, policy-loop readback disabled), loop interval jitter is tightly bounded: **mean 50.00 ms, median 50.00 ms, nearest-rank p95 52.3–52.9 ms, min ~30–32 ms, max ~68–73 ms, and zero intervals exceeding 100 ms**.
   - CPG phase advances via fixed-step increments (`dt=0.05 s`), exhibiting negligible average wall-clock phase drift (**<5 ms cumulative drift over ~58–60 s** of active stepping).

3. **Step 0 Timing Characterization Sweep (All 12 Servos):**
   - Conducted across 480 physical step-response trials ($D \in \{10, 25, 50, 100\}$~ms) in `data/step0_duration_sweep_all12/`.
   - Linear fit $t_{50\%}(D) = 58.95\,\text{ms} + 0.350 \cdot D$ ($R^2 = 0.454$). Intercept $t_0$ is uniform to within $\pm 1.2$~ms across all joint groups (calves $59.10$~ms, thighs $59.96$~ms, hips $57.78$~ms), demonstrating a common fixed timing component.
   - Conflates software framing, serial bus transmission, and mechanical inertia to 50% position (not pure transport dead time alone).

4. **Four-Bar Linkage Dataset Boundaries:**
   - **Calibration Sweeps (`DATA/02_fourbar_linkage/`):** Consist of **7 or 8 PWM sample points per leg**, from which the per-leg cubic polynomials ($y = c_3 x^3 + c_2 x^2 + c_1 x + c_0$) were fitted.
   - **Static Setpoint Check (`DATA/05_tracking_experiment/`):** A distinct verification pass across **11 commanded angles per leg** yielding a global 0.666° cubic MAE (BL: 0.595°). This was evaluated in a single ascending manual pass with ~1° measurement resolution; the 1.63° linear comparison represents a reconstructed sign-corrected comparator.

5. **Honest Stance on Causal Sim-to-Real Claims:**
   - Single-sample accelerometer spikes (such as the 23.4 m/s² peak in v136) indicate high-frequency chassis vibration, not calibrated foot-ground impact force.
   - Historical pilot hardware runs (v154–v156) are treated as exploratory pilot checks rather than transfer proofs; previous manual repositioning confounders were resolved by the standardized 20.0-s (400-step) runway protocol.
   - Both the 36-trial hardware campaign and the subsequent counterbalanced 8-trial ABBA runway validation demonstrate that at $N=4$ independent seeds per arm, attitude differences are descriptive and do not reach statistical significance ($p > 0.05$; ABBA paired $p \ge 0.44$ across all metrics). Claims of sim-to-real transfer improvements in quadruped locomotion require multi-seed replication because variation between independently trained policy checkpoints exceeds within-checkpoint execution repeatability on this platform.
   - Disclosed open confound in the 36-trial campaign: fixed treatment ordering ($\text{Arm 1} \to \text{Arm 3} \to \text{Arm 4}$) with minor battery start voltage sag ($12.20 \to 12.16 \to 12.12$~V) and motor warming; this ordering confound, rear-swing clipping, and pre-clamp observer mismatch were explicitly addressed in the follow-up matched-voltage and counterbalanced ABBA mitigation suites (`data/mitigation_suite/`).

6. **Statistical Verification Protocols (H1–H3 Automated Suites, 36-Trial Benchmark & Post-Audit Mitigation Suite):**
   - **36-Trial Hardware Factorial Replication & Bottleneck Audit (Completed):** 3 configurations (Arm 1 baseline, Arm 3 fixed 50-ms delay, Arm 4 treatment) $\times$ 4 training seeds $\times$ 3 repeated executions (36 trials total, 400 steps each). Table V (12-trial summary) and Table VI (seed-level breakdown) mathematically reconcile to $< 10^{-15}$ under sample standard deviation ($ddof=1$). Arm 4 achieves 29.3% lower raw policy action rate vs Arm 3 ($0.487$ vs $0.689$), accompanied by 39.9% higher heading drift ($3.05^\circ$/s vs $2.18^\circ$/s) and 8.6% higher Roll RMS ($3.15^\circ$ vs $2.90^\circ$). Re-auditing via [`scripts/paper/audit_paper_telemetry.py`](scripts/paper/audit_paper_telemetry.py) (`scripts/results/paper_telemetry_audit.json`, figures rendered by [`scripts/paper/generate_paper_figures.py`](scripts/paper/generate_paper_figures.py)) revealed legacy rear calf clamp pinning on **83.6%–85.8%** of walking steps and **-1.1%** net change in servo $|\Delta\mathrm{PWM}|$.
   - **Matched-Voltage Standing-Load Characterization (Completed):** Pairwise `in_air` vs. `on_ground_standing` testing at matched pack voltage ([`data/mitigation_suite/matched_voltage_summary.json`](data/mitigation_suite/matched_voltage_summary.json)) shows Step-0 motion onset $t_\text{first}$ is load-invariant ($p=0.892$), whereas 50% rise time $t_{50\%}$ increases by $+27.65\text{ ms}$ (Welch $p=0.015$) and interleaved 40-Hz periodic wave lag increases by $+36.81 \pm 21.32\text{ ms}$ under standing load.
   - **Counterbalanced 8-Trial ABBA Runway Validation (Completed):** Re-evaluates Arm 3 vs. Arm 4 across all 4 seeds with counterbalanced ordering (matched start voltage $p=0.566$), unclipped rear swing bounds (`55.96%–56.62%` rear pinning, `2.55–2.63 cm` rear FK $z$-excursion), and post-clamp observer feedback (`~observer_use_post_clamp = True`, MAE `1.14°–1.24°` Arm 3 / `2.35°–2.52°` Arm 4), finding no statistically significant Arm 4 vs. Arm 3 difference across all metrics ($p \ge 0.44$, [`data/mitigation_suite/runway_abba_summary.json`](data/mitigation_suite/runway_abba_summary.json)).
   - **H1 (Cross-Domain Actuator Lag):** Continuous 120 Hz cross-correlation with parabolic sub-sample peak interpolation, evaluating Two One-Sided Tests (TOST) against the pre-registered equivalence margin $\delta = \pm 15.0\text{ ms}$ ([`h1_compare_and_test.py`](scripts/benchmarks/h1_compare_and_test.py)).
   - **H2 (Observer Identification & Held-Out Generalization — VERIFIED & SUPPORTED):** 5-fold cross-validation selected 2nd-order LTI Model C ($\omega_n = 22.492\text{ rad/s}$, $\zeta = 0.889$). Single-pass paired Wilcoxon signed-rank test on held-out profiles achieved **$p = 0.03125$ ($n=5$ held-out profiles per calf)** vs the nominal 40-ms baseline, reducing error by 50.6% (FL), 62.1% (FR), 52.1% (BL), 51.1% (BR). The discrete 50-ms sample shift accounts for 48.1%–61.4% of baseline error reduction, making it the dominant factor. See [`scripts/results/h2/README.md`](scripts/results/h2/README.md) and [`scripts/results/h2/observer_reconciliation_summary.json`](scripts/results/h2/observer_reconciliation_summary.json).
   - **H3 (Locomotion Consequence & Factorial Verification):** $2 \times 2$ factorial ANCOVA ($\text{Train} \times \text{Deploy}$) over 12 randomized 15-second walking trials, partialing out battery voltage decay as a continuous covariate to prevent confounding ([`h3_statistical_analysis.py`](scripts/benchmarks/h3_statistical_analysis.py)).

