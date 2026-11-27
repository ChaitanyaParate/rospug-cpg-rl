# DATA — ROSpug CPG-RL Paper Dataset Index & Experimental Record

Complete index of empirical datasets, actuator characterization sweeps, multi-seed simulation and hardware benchmarks, reproducibility protocols, and future experimental extensions supporting the ROSpug CPG-RL hardware study.

---

## Executive Benchmark Summary

| Benchmark Campaign | Sample Size & Protocol | Verified Empirical Result | Primary Artifact |
|---|---|---|---|
| **36-Trial Multi-Seed Locomotion (`§03`)** | 4 seeds × 3 arms × 3 physical repeats (`20.0 s` runway, steps `61..400`) | **0 falls / recoveries** across all 36 trials; `6.17–6.30 ms` loop time; Arm 4 action rate `-29.3%` (`0.487 ± 0.071` vs. `0.689 ± 0.148`, paired $p=0.083$) | [`data/from_robot_raw/`](../data/from_robot_raw/) |
| **Step 0 Whole-Body Duration Sweep (`§10`)** | $N=480$ physical step trials across all 12 servos ($D \in \lbrace 10, 25, 50, 100 \rbrace$ ms) | $`t_{50\%}(D) = 58.95 + 0.350 \cdot D\text{ ms}`$ ($R^2 = 0.454$); uniform $t_0$ within $\pm 1.2\text{ ms}$; grouped bootstrap 95% CI $[0.328, 0.374]$ | [`data/step0_duration_sweep_all12/`](../data/step0_duration_sweep_all12/README.md) |
| **H1 Cross-Domain Actuator Lag (`§09`)** | $N=44$ matched physical/Isaac Lab calf records across FL, FR, BL, BR | Dynamic pooled mean lag $+62.4\text{ ms}$ (FL $+54.32$, FR $+55.79$, BL $+56.99$, BR $+82.55\text{ ms}$) | [`scripts/h1_benchmark/`](../scripts/h1_benchmark/) |
| **H2 Held-Out Observer Calibration (`§09`)** | 5-fold CV + 5 held-out profiles/calf (commit `4026b01`) | 1-sample `50 ms` shift yields `48.1%–61.4%` MAE reduction; per-calf Model C `51.0%–67.1%`; deployed shared observer `50.6%–62.1%` ($\omega_n=22.492, \zeta=0.889$) | [`scripts/results/h2/`](../scripts/results/h2/README.md) |
| **Multi-Seed Simulation Retraining (`§05`)** | 16 Isaac Lab runs (4 seeds × 4 arms, 3,000 iterations/run) | Arm 4 achieves lowest straight-line yaw rate ($0.2083 \pm 0.0130\text{ rad/s}$) & highest forward velocity reward ($4.756 \pm 0.122$), total return $902.8 \pm 26.3$ vs. $907.9 \pm 19.8$ (Arm 1) | `05_training_runs/` |
| **Static Four-Bar Calibration (`§02`)** | 4 legs (`FL, FR, BL, BR`), cubic polynomial LUT + static setpoint check | Static ascending cubic MAE `0.666°` (`3–5°` bidirectional branch spread in PWM sweep) | `02_fourbar_linkage/` |

---

## Directory Structure

```text
DATA/
├── README.md                              # Unified dataset index, benchmark tables & experimental protocol
├── analyze_hardware_log_timing.py         # Reproducible JSONL loop/phase timing summary tool
├── v136_timing_summary.json               # Loop-interval and phase-clock audit for v136
│
├── 01_actuator_characterisation/          # Servo bandwidth, step response, internal backlash, RTT & voltage sag
├── 02_fourbar_linkage/                    # Four-bar PWM-to-angle curves & cubic polynomial coefficients (4 legs)
├── 03_hardware_runs/                      # Archived developmental pilots (v49–v54, v154–v156); primary 36 trials in data/from_robot_raw/
├── 04_open_loop_runs/                     # Open-loop CPG hardware baselines (v44 trot/walk, v45 duty-factor aligned)
├── 05_training_runs/                      # Isaac Lab training run configurations & metadata
├── 05_tracking_experiment/                # Static calf linear vs. cubic mapping measurements (4 legs)
├── 06_obs_normaliser/                     # Observation normalizer statistics (archived 52-dim; active 56-dim in exported/)
├── 07_tensorboard_exports/                # TensorBoard scalar CSV exports (run36, run37)
└── 08_legacy_sb3_evals/                   # Archived MuJoCo / Stable-Baselines3 evaluation curves (.npz)
```

---

## Canonical Physical Locomotion Dataset (`data/from_robot_raw/`)

The primary physical hardware locomotion dataset resides in [`data/from_robot_raw/`](../data/from_robot_raw/):
- **36 physical JSONL logs:** 3 arms × 4 independent training seeds ($s \in \lbrace 42, 101, 2026, 31415 \rbrace$) × 3 repeated physical executions per arm/seed ($N=12$ trials per arm).
- **Protocol:** Standardized `20.0 s` runway execution (`400` policy steps at `20 Hz`, nominal `4.0 m` displacement on a `5.0 m` rubber runway).
- **Active Evaluation Window:** Steady-state steps `61..400` (`17.0 s`, `340` steps), excluding the initial `3.0 s` acceleration ramp.
- **Reliability:** `0` falls, `0` stalls, and `0` emergency recovery triggers across all 36 executions.

---

## §01 — Actuator Characterisation

**Source:** `scripts/calibration/hw_characterisation.json` and `01_actuator_characterisation/`

| File / Test Key | Measurement | Key Empirical Finding |
|---|---|---|
| `hw_characterisation_all_tests.json` | 20 bench hardware tests | Full bench characterisation suite |
| `Actuator_bandwidth.json` (Test 21) | Frequency sweep under 12-servo bus contention (suspended) | Coarse-grid `-3 dB` median crossing: `5.5 Hz` (range `3.5–6.5 Hz`) |
| `test6_bode_hip/thigh/calf` | Unloaded single-servo Bode sweep (`12.061 V`) | `-3 dB` = `5.5 Hz` (unloaded register readback) |
| `test7_step_hip/thigh/calf` | Servo-register step rise / settle | Rise `79.4 ms` (hip), `119.8 ms` (thigh), `80.2 ms` (calf); settle `222–237 ms` |
| `test8_rtt` | Host-to-servo read RTT (`300` transactions @ `10.974 V`) | Mean `20.10 ms`, p95 `23.18 ms`, max `40.44 ms` (`p5–p95`: `17–31 ms`) |
| `test9_backlash_hip/thigh/calf` | Internal servo backlash | `0.00021 rad` (hip/thigh), `0.00168 rad` (calf) |
| `test10_imu` | IMU static noise baseline | Y-accel bias `+0.589 m/s²`, baseline gyro noise |
| `test12_electrical` | 12-servo hold voltage sag | `50–170 mV` sag under static hold |
| `test13_fourbar` & `test15_friction` | Linkage & friction checks | Four-bar linkage sweep documented in `§02` |

### Simulation-to-Hardware Actuator Context
- **Simulated Actuator & Delay Model:** Isaac Lab uses `ActuatorNetMLPCfg` (torque prediction with effort limit `2.94 N·m`, velocity limit `10.47 rad/s`, armature `0.01`, friction `0.05`) combined with randomized command mixing `(1 - r) * current + r * previous` where `r ~ U(0.33, 0.80)` at `dt = 50 ms` (`16.5–40 ms` effective command delay).
- **Observer Bandwidth vs. Servo Dynamics:** The nominal command-history observer's continuous-equivalent cutoff is `2.7 Hz` ($\tau = 61.6\text{ ms}$, 10–90% rise `~135 ms`). On the physical hardware, sequential single-servo SDK queries (`bus_servo_read_and_unpack`) average `20.10 ms` per request (`~241 ms` for all 12 joints, exceeding the `50 ms` policy step); round-robin polling samples one servo per step (`0.6 s` per joint at `20 Hz`), motivating the closed-form software observers validated in `§09`–`§10` and runtime policy deployment with `servo_readback_poll.enabled = False`.

---

## §02 — Four-Bar Linkage & Static Calf Calibration

**Sources:** `02_fourbar_linkage/fourbar_pwm_angle_curves_all4legs.json`, `scripts/calibration/hw_characterisation_angles.json`, and `05_tracking_experiment/`

| Artifact | Scope | Measured Result |
|---|---|---|
| `fourbar_pwm_angle_curves_all4legs.json` | FL, FR, BL, BR ascending & descending PWM sweeps (`7–8` points/leg) | Cubic polynomial coefficients & `3°–5°` bidirectional linkage branch spread |
| `{FL,FR,BL,BR}_tracking_result.json` & `m1_tracking_summary.json` | `11` commanded targets (`-0.5` to `+0.5 rad` in `0.1 rad` steps) via `m1_open_loop_tracking.py` | Global ascending cubic MAE **`0.666°`** (manual protractor resolution `~1°`; linear comparator MAE `1.63°`) |
| `m1_tracking_plot.png` | Per-leg tracking comparison | Visual comparison across linear, sign-corrected linear, and cubic mappings |

---

## §03 — Physical Hardware RL Locomotion Benchmarks

### 36-Trial Multi-Seed Benchmark (`data/from_robot_raw/`) — Primary Evaluation

**Protocol Controls:** Interleaved blocks (`[Arm 1 -> Arm 3 -> Arm 4]` per seed) separated by mandatory `60 s` motor cooldown intervals, verified pre-trial battery voltage ($V_\text{pack} \ge 12.0\text{ V}$), asynchronous background IMU polling (~200 Hz), and observer-estimated joint states (`servo_readback_poll.enabled = False`).

#### Execution-Level Aggregates ($N=12$ Trials per Arm, Table IV in Paper)

Values are sample mean $\pm$ sample SD across all 12 physical executions per arm ($\text{ddof}=1$):

| Metric | Arm 1 (Nominal Baseline) | Arm 3 (Fixed 50 ms Delay) | Arm 4 (50 ms + 2nd-Order Obs) |
|---|:---:|:---:|:---:|
| **Training Delay** | $\mathcal{U}[16.5\text{–}40]$\,ms | Fixed 50\,ms | Fixed 50\,ms |
| **Deployed Observer** | 1st-Order Nominal ($\tau=40$\,ms) | 1st-Order Nominal ($\tau=40$\,ms) | Calibrated 2nd-Order ($\omega_n=22.492, \zeta=0.889$) |
| **Start Voltage ($V_\text{pack}$)** | $12.20 \pm 0.13$\,V | $12.16 \pm 0.11$\,V | $12.12 \pm 0.09$\,V |
| **Roll RMS (°)** | $2.97 \pm 0.79$ | $2.90 \pm 0.88$ | $3.15 \pm 0.68$ |
| **Peak Roll (°)** | $6.11 \pm 1.03$ | $6.02 \pm 1.08$ | $6.42 \pm 0.85$ |
| **Pitch RMS (°)** | $2.19 \pm 0.19$ | $2.25 \pm 0.45$ | $2.16 \pm 0.24$ |
| **Pitch Mean (°)** | $-0.64 \pm 0.89$ | $-0.16 \pm 1.18$ | $+0.12 \pm 0.86$ |
| **Pitch Fluctuation SD (°)** | $1.92 \pm 0.11$ | $1.98 \pm 0.22$ | $2.00 \pm 0.15$ |
| **Yaw Drift Rate (°/s)** | $2.07 \pm 1.02$ | $2.18 \pm 0.61$ | $3.05 \pm 0.85$ |
| **Net Heading Drift (°)** | $+35.13 \pm 17.40$ | $+37.11 \pm 10.42$ | $+51.77 \pm 14.44$ |
| **Action Rate $\lVert\Delta a\rVert$** | $0.685 \pm 0.140$ | $0.689 \pm 0.135$ | $\mathbf{0.487 \pm 0.067}$ |
| **ORT Inference (ms)** | $0.34 \pm 0.03$ | $0.35 \pm 0.05$ | $0.33 \pm 0.02$ |
| **Control Loop Time (ms)** | $6.17 \pm 0.11$ | $6.25 \pm 0.14$ | $6.30 \pm 0.07$ |

*Control Loop Timing:* Loop duration (`6.17–6.30 ms`) spans loop entry to outbound servo command dispatch using background IMU updates and closed-form software observer joint state estimation (`servo_readback_poll.enabled = False`).

#### Seed-Level Breakdown ($N=4$ Seeds, Table V in Paper)

Values are sample mean $\pm$ within-seed sample SD across 3 repeated physical executions per seed ($\text{ddof}=1$):

| Arm | Seed | Roll RMS (°) | Peak Roll (°) | Net Drift (°) | Action Rate $\lVert\Delta a\rVert$ |
|---|:---:|:---:|:---:|:---:|:---:|
| **Arm 1** | 42 | $3.18 \pm 0.52$ | $6.62 \pm 0.82$ | $+49.9 \pm 5.6$ | $0.854 \pm 0.044$ |
| **Arm 1** | 101 | $3.41 \pm 0.83$ | $6.55 \pm 1.00$ | $+31.9 \pm 4.3$ | $0.633 \pm 0.036$ |
| **Arm 1** | 2026 | $3.09 \pm 1.10$ | $6.00 \pm 1.45$ | $+10.4 \pm 3.5$ | $0.505 \pm 0.024$ |
| **Arm 1** | 31415 | $2.22 \pm 0.21$ | $5.28 \pm 0.60$ | $+48.3 \pm 9.3$ | $0.747 \pm 0.050$ |
| **Arm 3** | 42 | $3.39 \pm 0.19$ | $6.67 \pm 0.30$ | $+27.2 \pm 3.3$ | $0.591 \pm 0.002$ |
| **Arm 3** | 101 | $2.77 \pm 1.13$ | $5.42 \pm 1.19$ | $+35.4 \pm 8.2$ | $0.656 \pm 0.021$ |
| **Arm 3** | 2026 | $2.53 \pm 1.15$ | $5.78 \pm 1.22$ | $+50.3 \pm 3.0$ | $0.907 \pm 0.037$ |
| **Arm 3** | 31415 | $2.93 \pm 1.01$ | $6.20 \pm 1.43$ | $+35.6 \pm 9.6$ | $0.603 \pm 0.013$ |
| **Arm 4** | 42 | $2.85 \pm 0.49$ | $5.97 \pm 0.70$ | $+39.9 \pm 3.9$ | $0.394 \pm 0.021$ |
| **Arm 4** | 101 | $2.68 \pm 0.13$ | $5.87 \pm 0.21$ | $+69.1 \pm 4.4$ | $0.564 \pm 0.022$ |
| **Arm 4** | 2026 | $3.51 \pm 0.73$ | $6.90 \pm 0.99$ | $+39.5 \pm 9.5$ | $0.479 \pm 0.022$ |
| **Arm 4** | 31415 | $3.57 \pm 0.90$ | $6.93 \pm 0.98$ | $+58.6 \pm 7.9$ | $0.509 \pm 0.027$ |

**Exact Variance Reconciliation:** For $n=3$ repeats per seed across $K=4$ seeds ($N=12$), pooled execution variance decomposes exactly as:
$$s_{\text{all}}^2 = \frac{\sum_{j=1}^4 (n-1) s_j^2 + \sum_{j=1}^4 n (\bar{x}_j - \bar{x})^2}{N-1} = \frac{\sum_{j=1}^4 2 s_j^2 + \sum_{j=1}^4 3(\bar{x}_j - \bar{x})^2}{11}$$

#### Statistical Highlights
1. **Action Rate Smoothing:** Under matched `50 ms` simulation delay, the calibrated 2nd-order observer reduces seed-level action rate $\lVert\Delta a\rVert$ by `29.3%` (`0.487 ± 0.071` vs. `0.689 ± 0.148`; paired $t$-test $p = 0.083$, Welch $t$-test $p = 0.064$).
2. **Heading & Attitude Comparisons:** Across the 4 seeds, Arm 4 shows a `+39.9%` higher heading drift rate (`3.05 ± 0.85°/s` vs. `2.18 ± 0.61°/s`; paired $p = 0.222$), while Roll RMS (paired $p = 0.528$, Arm 1 vs. Arm 3 $p = 0.854$) and Pitch RMS (paired $p = 0.697$) remain consistent across arms.
3. **Hierarchical Variance Structure:** Within-checkpoint repeatability ($\sigma_{\text{within}} \in [6.1^\circ, 6.8^\circ]$) is consistently smaller than between-seed variation ($\sigma_{\text{between}} \in [9.6^\circ, 18.4^\circ]$), with variance ratios of `3.0×` (Arm 1), `1.4×` (Arm 3), and `2.1×` (Arm 4), underscoring the value of multi-seed hardware evaluation.
4. **Power Scaling:** At the observed paired standard deviations ($s_d = 0.6889^\circ$ for Roll RMS; $s_d = 19.0385^\circ$ for net heading drift), detecting small effects of $\delta = 0.25^\circ$ in Roll RMS and $\delta = 15.0^\circ$ in heading drift would scale to $N \approx 62$ and $N \approx 15$ seeds respectively.

### Historical Development Archives (`03_hardware_runs/`, `hardware_run_log/`)
Earlier developmental telemetry logs chronicle the systematic diagnosis and resolution of sim-to-real hardware alignment issues (see [`hardware_run_log/DEBUGGING_CHRONICLE.md`](../hardware_run_log/DEBUGGING_CHRONICLE.md)):
- **`v49–v50` (Run 36):** Initial RL hardware walking tests (`55.1 s`, `24.4 Hz`, `+0.166 m/s`), identifying STM32 serial IMU crosstalk resolved in **`v54`** via a 3-sample per-axis gyro median filter.
- **`v51–v62` (Run 43 → Run 44.2):** Transition from 8-dim residual to 16-dim PMTG control and symmetric diagonal calf/hip penalties (`v60` `35.7 s` walk with `|LF-RB| = 0.0034 rad`).
- **`v63–v81` (Run 44.3):** Resolved Gompertz curriculum schedule clamping, observation history buffer indexing (`obs[30:46]`), `_joint_names` ordering, and URDF-to-servo thigh axis alignment, culminating in coordinated 4-leg trotting (`v81`, `184` steps) and closed-loop yaw stabilization (`v192/trial108`: `+1.36°` end yaw over `30.0 s`).
- **`v136` (Single Descriptive Timing Run):** `1,206` steps (`60.3 s` span), reproducible via [`analyze_hardware_log_timing.py`](analyze_hardware_log_timing.py) (`1,205` loop-start intervals: mean `50.004 ms`, median `49.999 ms`, p95 `52.947 ms`; phase clock within `4.9 ms` of wall time over `59.255 s`).
- **`v154–v156` (Early Seed-101 Pilot Runs, Superseded):** Exploratory single-seed (`seed 101`) trials (`30.40 s` for `v154`/`v155`; `39.45 s`/`39.85 s` for `v156`) superseded for formal statistical evaluation by the 36-trial multi-seed benchmark in `data/from_robot_raw/`.

---

## §04 — Open-Loop CPG Baselines (`04_open_loop_runs/`)

- **`v44_stable_trot_walk`:** First stable hardware open-loop trot (`1,158` steps, `48 s`) and walk (`1,044` steps, `43 s`), providing physical excitation trajectories for `ActuatorNet` data collection.
- **`v45_duty_factor_aligned`:** Verified duty-factor kinematic alignment with Isaac Lab (`trot` `0.60–0.65`, `walk` `0.70–0.75`, guaranteeing $\ge 2$ grounded feet without flight phases).

---

## §05 — Isaac Lab Training Runs (`05_training_runs/`)

- **`run36_anti_spin` & `run37_model4000`:** Early 8-dim residual policies (`rew_scale_yaw_drift=-30.0`).
- **`run44_pmtg_16dim` -> `run44.3_fresh_scratch`:** PMTG architecture evolution introducing symmetric calf bounds (`0.80 rad`), diagonal asymmetry penalties, and Gompertz schedule fixes.
- **Multi-Seed Retraining Benchmark (`16` Runs):** 4 seeds ($42, 101, 2026, 31415$) × 4 delay/observer configurations (`3,000` iterations/run). Arm 4 achieves lowest in-sim yaw rate ($0.2083 \pm 0.0130$ vs. $0.2299 \pm 0.0058\text{ rad/s}$ for Arm 1, `-9.4%`) and highest forward velocity reward ($4.756 \pm 0.122$ vs. $4.701 \pm 0.079$), with total return $902.8 \pm 26.3$ vs. $907.9 \pm 19.8$ for Arm 1 (broad domain randomization $\mathcal{U}[20, 80]\text{ ms}$ yields $846.4 \pm 9.8$).

---

## §06 — Observation Normaliser (`06_obs_normaliser/`)

- Active policies export `exported/obs_stats.npz` (`obs_norm = clip((obs - mean) / sqrt(var + 1e-8), -10, +10)`).
- Legacy `52`-dim `obs_stats_model4000` files in `06_obs_normaliser/` are preserved as archival reference from the 8-dim era.

---

## §07 & §08 — TensorBoard Exports & Legacy MuJoCo Baselines

- **`07_tensorboard_exports/`:** Scalar CSV exports for `run36_anti_spin` (`1,482` rows, `14` columns) and `run37_model4000` (`1,014` rows, `14` columns).
- **`08_legacy_sb3_evals/`:** Archived Stable-Baselines3 / MuJoCo evaluation `.npz` curves (`Phase 2–8`, peak reward `4,059 ± 95` in `Phase 5v2`, legacy 9-dim action space).

---

## §09 — H1 Cross-Domain Lag & H2 Observer Calibration (`scripts/h1_benchmark/`, `scripts/results/h2/`)

| Artifact | Description | Status |
|---|---|---|
| [`scripts/h1_benchmark/`](../scripts/h1_benchmark/) | `44` physical calf JSONL logs (`11` profiles across FL, FR, BL, BR) + matched Isaac Lab replays (`execution_mode: physical_serial_readback`) | Frozen (`4026b01`) |
| `scripts/results/h2/calibrated_observer_params.json` | Continuous 2nd-order dynamics ($\omega_n \in [13.68, 21.05]\text{ rad/s}, \zeta \in [0.649, 0.895]$) | Verified |
| `scripts/results/h2/h2_fair_baselines_evaluation_results.json` | 4-way held-out baseline comparison across all 4 calves (`5` held-out profiles/leg) | Verified |
| `scripts/results/h2/h2_timing_and_shifts_analysis.json` | Interval stability ($\Delta t = 49.99 \pm 0.79\text{ ms}$, $N=8,756$ transitions) & discrete shift analysis | Verified |

### Held-Out Dynamic Calibration Results
- **H1 Dynamic Lag:** Hardware register readback lags nominal undelayed simulation by `+54.32 ms` (FL), `+55.79 ms` (FR), `+56.99 ms` (BL), and `+82.55 ms` (BR; pooled mean `+62.4 ms`).
- **H2 5-Fold CV & Held-Out MAE (across FL, FR, BL, BR):**
  - *Nominal 40-ms 1st-order filter:* `1.851°` (FL), `1.850°` (FR), `1.922°` (BL), `2.447°` (BR).
  - *Nominal + 1-sample (`50 ms`) shift:* `0.961°`, `0.715°`, `0.921°`, `1.180°` (**`48.1%–61.4%`** reduction).
  - *Per-calf 2nd-order Model C:* `0.907°`, `0.719°`, `0.916°`, `0.804°` (**`51.0%–67.1%`** reduction).
  - *Deployed FL-derived shared observer ($\omega_n=22.492\text{ rad/s}, \zeta=0.889$):* `0.915°`, `0.702°`, `0.921°`, `1.197°` (**`50.6%–62.1%`** reduction; BR differs by `1.197°` vs. `0.804°` per-leg fit).

---

## §10 — Step 0 Whole-Body Duration & Latency Sweep (`data/step0_duration_sweep_all12/`)

| Artifact | Description |
|---|---|
| [`data/step0_duration_sweep_all12/`](../data/step0_duration_sweep_all12/README.md) | `480` physical step-response JSONL files across all 12 servos ($D \in \lbrace 10, 25, 50, 100 \rbrace\text{ ms}$, bidirectional, 5 repeats) |
| `step0_clustered_uncertainty.json` | Cluster-robust sandwich SE (`df=11`) and grouped bootstrap ($B=10{,}000$) results |
| `scripts/paper/analyze_step0_duration_sweep.py` | Automated extraction of $t_\text{onset}$, $`t_{50\%}`$, $`t_{90\%}`$, and linear regressions |

- **Step Amplitude & Regression:** Commanded as $\pm 21$ PWM ticks ($\approx \pm 0.088\text{ rad}$ under the $240^\circ$ servo scale); global regression $`t_{50\%}(D) = 58.95\text{ ms} + 0.350 \cdot D`$ ($R^2 = 0.454$).
- **Joint-Group Uniformity:** Intercept $t_0$ is consistent across all three joint groups within $\pm 1.2\text{ ms}$ (`59.10 ms` calves, `59.96 ms` thighs, `57.78 ms` hips).
- **Clustered Uncertainty:** Grouped bootstrap 95% CI on slope $\alpha$: $[0.328, 0.374]$ (intercept 95% CI $[56.5, 61.8]\text{ ms}$), placing the servo bus firmly in a **hybrid delay regime** ($0.2 \le \alpha < 0.4$) rather than pure wire delay ($\alpha=0$) or pure velocity ramp ($\alpha=0.5$).

---

## Reproducibility Protocol, Experimental Scope & Future Extensions

### Reproducibility & Logging Standards
Hardware telemetry records in this study capture:
1. Monotonic timestamps (`loop_start`, `cpg_update`, `onnx_inference`, `cmd_dispatch`) verified with `DATA/analyze_hardware_log_timing.py`.
2. Pre-trial pack voltage ($V_\text{pack} \ge 12.0\text{ V}$), exported ONNX model SHA-256, observation normalizer stats, and observer parameterization ($\omega_n, \zeta, \tau$).
3. Full runway geometry (`5.0 m` rubber mat, `20.0 s` execution window, steady-state steps `61..400`), cooldown cadence (`60 s`), and sensor polling state (`servo_readback_poll.enabled: False`).

### Experimental Scope
- **Actuator Sensing Modalities:** Bench and H1/H2 register feedback comes from internal potentiometer readback (`physical_serial_readback`), characterizing electromechanical bus + servo dynamics cleanly without ground reaction loads; loaded stance-phase effects are separately quantified in the matched-voltage load and 8-trial ABBA suites in [`data/mitigation_suite/`](../data/mitigation_suite/matched_voltage_summary.json) (`+27.65 ms` shift in $`t_{50\%}`$, $p=0.015$).
- **Factorial Block Ordering & Mitigation Follow-Up:** The 36-trial campaign used fixed interleaved blocks (`[Arm 1 -> Arm 3 -> Arm 4]`), isolating within-seed vs. between-seed variance; unclipped post-clamp symmetry and ordering effects are subsequently evaluated in the randomized/ABBA mitigation suite (`docs/HARDWARE_BENCHMARKS.md`).

### Planned Hardware & Experimental Extensions (Future Work)
1. **External Motion Capture & Optical Shank Tracking:** Integrate motion capture (e.g., OptiTrack / Vicon) or synchronized optical lower-leg markers to measure absolute ground-truth forward velocity ($|v_x - v_x^\text{cmd}|$) and directly separate four-bar output deflection ($q(t)$) from internal servo potentiometer readback ($\hat{q}(t)$).
2. **Randomized $2\times 2$ Factorial Completion:** Add physical deployment of Arm 2 (nominal delay + calibrated 2nd-order observer) under fully randomized block ordering to isolate delay and observer main effects independently of battery voltage/thermal progression.
3. **Foot Contact Force Instrumentation & Bulk Servo Readback:** Add dynamic foot contact/GRF sensing during gait cycles and benchmark Hiwonder `CMD_MULT_SERVO_POS_READ` (`0x15`) packet latency to assess synchronized hardware state feedback within the `50 ms` loop budget.
