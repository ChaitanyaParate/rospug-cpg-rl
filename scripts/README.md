# ROSpug H1–H3 Experimental Benchmark & Analysis Suite

> **Target Venue:** Robotics: Science and Systems (RSS 2027)  
> **Target Paper:** [`diagnosing_and_mitigating_sim_to_real_failures_in_low_cost_servo_actuated_quadruped_locomotion.tex`](file:///home/chaitanya/paper/diagnosing_and_mitigating_sim_to_real_failures_in_low_cost_servo_actuated_quadruped_locomotion.tex)  
> **Master Protocol:** [`H1_H3_IMPLEMENTATION_PLAN.md`](benchmarks/H1_H3_IMPLEMENTATION_PLAN.md)  
> **Hardware Target:** Hiwonder ROSpug (NVIDIA Jetson Nano Developer Kit, 12-DOF Bus-Servo Quadruped)

---

## 1. Overview & Scientific Purpose

This suite provides the complete, pre-registered experimental toolchain to test the three central hypotheses of the paper without circularity, without manual video file transfers, and strictly within the robot's physical hardware constraints:

1. **Hypothesis H1 (Observer Domain Mismatch):** Under matched command profiles, command-derived synthetic observer error differs significantly between simulation (Isaac Lab PhysX PD plant) and physical hardware (serial-bus servo + four-bar linkage plant) against independent ground truth.
2. **Hypothesis H2 (Offline Observer Calibration):** An observer identified/calibrated via 5-fold cross-validation strictly on a calibration dataset significantly reduces physical state-estimation error on held-out test profiles (novel frequencies, amplitudes, and gait replays) compared to nominal (40 ms) and domain-randomized baselines.
3. **Hypothesis H3 (Locomotion Observer Consistency):** In a full $2 \times 2$ factorial experiment (Training Observer $\times$ Deployed Observer) with multiple seeds, observer consistency significantly affects physical locomotion outcomes ($d_x$, drift, stability) when partialing out battery voltage sag.

---

## 2. Network Topology & Connection Guide

The development environment operates in a **Dual-Network Architecture** allowing concurrent internet connectivity (for IDE/cloud tools) and real-time headless robot control with zero Wi-Fi packet drops.

```
+---------------------------------------------------------------------------------------------------+
|                                      DUAL-NETWORK TOPOLOGY                                        |
+---------------------------------------------------------------------------------------------------+
|  [Host PC / Dev Machine]                                                                           |
|    ├── enp4s0 (Ethernet): 172.18.43.153/22  --> Campus Gateway (172.18.40.1) [INTERNET ONLINE]    |
|    └── wlo1   (Wi-Fi):    192.168.149.98/24 --> Robot Hotspot HW-6622A019   [ROBOT CONTROL]      |
|                                                     │                                             |
|                                                     ▼                                             |
|  [Hiwonder ROSpug - Jetson Nano]                                                                  |
|    └── wlan0 (AP Mode):   192.168.149.1/24  <-- Default Gateway & SSH Target                     |
+---------------------------------------------------------------------------------------------------+
```

### 2.1 Connecting to the Robot

1. **Verify Wi-Fi Link:** Ensure your laptop Wi-Fi is connected to SSID `HW-6622A019` (password: `hiwonder`).
2. **Verify Internet Link:** Ensure your laptop Ethernet cable is plugged into your campus/lab LAN port.
3. **Check Routing & Ping:**
   ```bash
   # 1. Ping the robot over the dedicated 192.168.149.x subnet (typical ping: 2-5 ms):
   ping -c 3 192.168.149.1

   # 2. Verify SSH port is open:
   nc -zv -w 2 192.168.149.1 22
   ```

### 2.2 Passwordless SSH Login
The host PC's SSH public key (`~/.ssh/id_ed25519.pub`) is pre-installed on the robot. You can connect instantly without entering a password:
```bash
ssh hiwonder@192.168.149.1
```

### 2.3 Pre-Flight Jetson Port Unlocking (Mandatory Before Running Hardware Tests)
On the robot, background ROS systemd services may lock the STM32 serial bus (`/dev/rrc`). Before executing hardware sweeps, run:
```bash
ssh hiwonder@192.168.149.1 "sudo systemctl stop pug_bringup.service; sudo killall -9 rosmaster roslaunch 2>/dev/null || true"
```

---

## 3. Script Inventory & Directory Manifest

| Script | Purpose | Execution Mode | Output Artifacts |
|---|---|---|---|
| [`validate_optical_vs_readback.py`](benchmarks/validate_optical_vs_readback.py) | 1-time 20s live webcam validation of 3rd-order linkage polynomial vs ArUco markers. | Host PC (Live USB Camera) | `results/optical/` |
| [`h1_hw_benchmark.py`](benchmarks/h1_hw_benchmark.py) | Executes matched 11 profiles on robot at 20 Hz with 40 Hz single-servo serial readbacks. | Robot / SSH (`/dev/rrc`) | `h1_benchmark/*.jsonl` |
| [`h1_sim_benchmark.py`](benchmarks/h1_sim_benchmark.py) | Executes matched 11 profiles in Isaac Lab simulation (120 Hz PhysX, 25-50ms latency ring buffer). | Dev PC (Isaac Lab / Mock) | `h1_sim_benchmarks/*.jsonl` |
| [`h1_compare_and_test.py`](benchmarks/h1_compare_and_test.py) | 120 Hz continuous cross-correlation with parabolic peak fit; TOST equivalence test ($\pm 15\text{ ms}$). | Dev PC (Python / SciPy) | `results/h1/` |
| [`h2_calibrate_observer.py`](benchmarks/h2_calibrate_observer.py) | 5-fold cross-validation across Models A–D on calibration set; selects & freezes winning Model C. | Dev PC (Python / SciPy) | `results/h2/` |
| [`h2_evaluate_held_out.py`](benchmarks/h2_evaluate_held_out.py) | Single-pass evaluation of frozen observer on held-out test data vs nominal & randomized baselines. | Dev PC (Python / SciPy) | `results/h2/` |
| [`h2_evaluate_fair_baselines.py`](benchmarks/h2_evaluate_fair_baselines.py) | 4-way multi-baseline comparison (Nominal 40ms, Tuned 1st, Tuned Delay, 2nd-Order LTI) across all 4 legs. | Dev PC (Python / SciPy) | `results/h2/h2_fair_baselines_evaluation_results.json` |
| [`analyze_h2_timing_and_shifts.py`](benchmarks/analyze_h2_timing_and_shifts.py) | Monotonic sample-period jitter & discrete sample shift sensitivity diagnostic ($\{-2, -1, 0, +1, +2\}$). | Dev PC (Python / SciPy) | `results/h2/h2_timing_and_shifts_analysis.json` |
| [`h3_trial_manager.py`](benchmarks/h3_trial_manager.py) | Interactive headless trial manager for 12 walking trials (3 min walking / 9 min total session time). | Host / Robot over SSH | `results/h3/h3_locomotion_trials.jsonl` |
| [`h3_statistical_analysis.py`](benchmarks/h3_statistical_analysis.py) | Full $2 \times 2$ factorial ANCOVA partialing out battery voltage decay as a continuous covariate. | Dev PC (Python / SciPy) | `results/h3/` |

### 3.1 Directory Layout & Artifact Storage

```
scripts/
├── README.md                           # Toolchain instructions and protocol
├── benchmarks/                         # H1, H2, H3 validation & optical benchmark suite
│   ├── H1_H3_IMPLEMENTATION_PLAN.md    # Mathematical protocol & hypotheses
│   ├── validate_optical_vs_readback.py # Pre-flight ArUco optical gate
│   ├── h1_hw_benchmark.py              # Bench sweep executor (robot)
│   ├── h1_sim_benchmark.py             # Sim sweep executor (Isaac Lab)
│   ├── h1_compare_and_test.py          # Continuous 120 Hz cross-correlation & TOST
│   ├── h1_optical_delay_test.py        # Step-0 duration sweep collector
│   ├── h2_calibrate_observer.py        # 5-fold CV & model selection
│   ├── h2_evaluate_held_out.py         # Held-out evaluation & Wilcoxon testing
│   ├── h2_evaluate_fair_baselines.py   # 4-way baseline evaluation across 4 legs
│   ├── h2_reconcile_observer.py        # Option A vs. B observer reconciliation
│   ├── h2_shifted_second_order_ablation.py
│   ├── h2_shifted_second_order_stability.py
│   ├── analyze_h2_timing_and_shifts.py # Monotonic timing & shift sensitivity diagnostic
│   ├── h3_trial_manager.py             # Factorial floor trial manager
│   └── h3_statistical_analysis.py      # ANCOVA with battery voltage covariate
├── calibration/                        # Hardware bench & servo calibration tools + JSON snapshots
├── mitigation/                         # Matched-voltage load suite, 3-cycle backlash, ABBA runway scripts
├── paper/                              # Telemetry audit, figure generation, & data organizers
├── isaac_phase2/                       # Isaac Lab Phase 2 queue & replay runners
├── deploy/                             # SSH sync & trial dispatchers (`sync_to_robot.sh`, `deploy_and_run_trial.sh`)
├── h1_benchmark/                       # Frozen hardware benchmark JSONL runs (44 profiles: FL, FR, BL, BR)
├── h1_sim_benchmarks/                  # Matched simulation benchmark JSONL runs
└── results/                            # Structured experimental result directories
    ├── optical/                        # Optical validation JSON and plots
    ├── h1/                             # H1 TOST equivalence statistics & Bode plots
    ├── h2/                             # Validated H2 output artifacts
    │   ├── README.md                   # Full H2 empirical report & reviewer resolutions
    │   ├── calibrated_observer_params.json          # Primary frozen Model C parameters
    │   ├── h2_cross_validation_selection.png        # 5-fold CV selection bar chart
    │   ├── h2_held_out_evaluation_results.json      # Single-pass held-out test report
    │   ├── h2_held_out_evaluation.png               # Baseline comparison bar chart
    │   ├── h2_fair_baselines_evaluation_results.json# Comprehensive Table II evaluation
    │   ├── h2_timing_and_shifts_analysis.json       # Monotonic dt & sample shift telemetry
    │   └── per_leg/                                 # Per-quadrant detailed outputs
    │       ├── FL/                     # FL calibrated params, held-out JSON, CV & held-out plots
    │       ├── FR/                     # FR calibrated params, held-out JSON, CV & held-out plots
    │       ├── BL/                     # BL calibrated params, held-out JSON, CV & held-out plots
    │       └── BR/                     # BR calibrated params, held-out JSON, CV & held-out plots
    └── h3/                             # H3 floor locomotion trial manifests & ANCOVA reports
```

---

## 4. End-to-End Experimental Workflow

```mermaid
flowchart TD
    subgraph PREP ["Stage 0: Rig & Power Setup"]
        STAND["Mount robot in suspension stand<br>Plug in 12.0V DC Wall Power Adapter (Zero Battery Drain)"]
    end

    subgraph PHASE1 ["Stage 1: Optical Ground Truth Validation (20 Seconds)"]
        CAM["Point USB Webcam at FL leg<br>Run validate_optical_vs_readback.py"]
        CAM --> GATES{"Validation Gates:<br>1. MAE <= 0.50°<br>2. Lag Diff <= 3.0 ms<br>3. Compliance <= 1.20°"}
        GATES -->|PASSED| LOCK["Linkage Polynomial Verified<br>Unplug USB camera (Zero Video Recording)"]
    end

    subgraph PHASE2 ["Stage 2: H1 Actuator Benchmarking (30 Minutes)"]
        LOCK --> HW_SWEEP["h1_hw_benchmark.py --leg FL --joint calf<br>Run Unloaded & 4.05N Loaded Sweeps (40 Hz readback)"]
        LOCK --> SIM_SWEEP["h1_sim_benchmark.py --leg FL --joint calf<br>Simulate PhysX 120 Hz matching code path"]
        HW_SWEEP & SIM_SWEEP --> TOST["h1_compare_and_test.py<br>Continuous 120 Hz Cross-Correlation & TOST Equivalence (+-15 ms)"]
    end

    subgraph PHASE3 ["Stage 3: H2 Observer Identification (Offline CV)"]
        TOST --> CV["h2_calibrate_observer.py<br>5-Fold Cross Validation across Models A-D on Calibration Set"]
        CV --> FREEZE["Freeze Calibrated Parameters<br>(results/h2/calibrated_observer_params.json)"]
        FREEZE --> HELDOUT["h2_evaluate_held_out.py<br>Single-Pass Test on Held-Out Data (Wilcoxon p < 0.05)"]
    end

    subgraph PHASE4 ["Stage 4: H3 Locomotion Consequence (9 Minutes on 1 Battery)"]
        HELDOUT --> TRACK["Lay 4.5 m tape track on floor<br>Fully charge single battery (>12.4 V)"]
        TRACK --> H3_RUN["h3_trial_manager.py<br>Execute 12 randomized trials (15.0 s walk each)"]
        H3_RUN --> ANCOVA["h3_statistical_analysis.py<br>Run 2x2 Factorial ANCOVA with Battery Voltage Covariate"]
    end

    PREP --> PHASE1
```

---

## 5. Detailed Step-by-Step Instructions

### Step 1: Pre-Flight Optical Validation (1 Run, 20 Seconds)
* **Goal:** Prove to RSS reviewers that the 3rd-order linkage polynomial accurately matches physical shank angle so that all subsequent 132 sweeps can run via pure serial readback without cameras.
* **Command:**
  ```bash
  python3 scripts/benchmarks/validate_optical_vs_readback.py --leg FL
  ```
* **Execution details:** Grabs frames live into RAM via OpenCV (`cv2.VideoCapture`). No video files are saved to disk. Verifies all 3 validation gates and exports `optical_vs_readback_validation.json` and `.png` in `scripts/results/optical/`.

---

### Step 2: Automated Hardware Bench Sweeps (H1 & H2)
* **Goal:** Benchmark command-derived observer dynamics against physical actuator response across 11 matched command profiles.
* **Commands:**
  ```bash
  # 1. Unloaded baseline suite (11 profiles, ~3.5 minutes):
  python3 scripts/benchmarks/h1_hw_benchmark.py --leg FL --joint calf --load unloaded

  # 2. Stance-loaded suite (hang 413 g / 4.05 N weight on FL foot):
  python3 scripts/benchmarks/h1_hw_benchmark.py --leg FL --joint calf --load 4.05N

  # 3. Front-right symmetry check (optional, 4 profiles):
  python3 scripts/benchmarks/h1_hw_benchmark.py --leg FR --joint calf --load unloaded
  ```
* **Safety clamps:** The script automatically clamps commands within deployment safety limits (FL Calf: `[480, 550]` PWM, FL Thigh: `[632, 710]` PWM). All other 10 servos are held locked at neutral.

---

### Step 3: Simulation Matching & TOST Equivalence Testing (H1)
* **Goal:** Execute the exact matching training simulation code path (including latency buffer and PhysX PD drive) and evaluate equivalence against physical hardware.
* **Commands:**
  ```bash
  # 1. Run simulation benchmark matching profiles:
  python3 scripts/benchmarks/h1_sim_benchmark.py --leg FL --joint calf

  # 2. Run continuous cross-correlation and TOST statistical test:
  python3 scripts/benchmarks/h1_compare_and_test.py --leg FL --joint calf --margin 15.0
  ```
* **Outputs (saved in `scripts/results/h1/`):** 
  * `h1_tost_statistical_results.json`: Contains TOST $p$-values ($p_1, p_2, p_\text{overall}$), Cohen's $d$, and 95% confidence intervals.
  * `h1_sim_vs_hw_comparison.png`: Publication comparative bar chart and equivalence margin interval.

---

### Step 4: 5-Fold Cross-Validation & Held-Out Observer Evaluation (H2)
* **Goal:** Identify the optimal observer architecture without investigator bias using cross-validation on calibration profiles only, freeze parameters, and evaluate on held-out profiles.
* **Commands:**
  ```bash
  # 1. 5-Fold Cross-Validation (Model Selection on 0.5 Hz, 1.5 Hz + Steps):
  python3 scripts/benchmarks/h2_calibrate_observer.py --leg FL --joint calf

  # 2. Single-pass evaluation on Held-Out Test Set (1.0 Hz, 3.0 Hz + Gait Replay):
  python3 scripts/benchmarks/h2_evaluate_held_out.py --leg FL --joint calf
  ```
* **Statistical Criterion & Verification Status:** Evaluates frozen calibrated observer against nominal (40 ms) and domain-randomized baselines via paired Wilcoxon signed-rank tests ($p < 0.05$). **Status: VERIFIED & SUPPORTED ACROSS ALL 4 LEGS ($p = 0.03125$ for all legs)**.

#### 4-Leg Held-Out Validation Summary (Table II Multi-Baseline)

| Leg | Winning Model | Fitted Parameters | Nominal 40ms MAE | Tuned 1st-Order MAE | Calibrated Model C MAE | Error Red. vs Nom | Error Red. vs T1 | Wilcoxon $p$-value |
|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|
| **FL** | **Model C** (2nd-Order LTI) | $\omega_n = 22.00\text{ rad/s}$, $\zeta = 0.920$ ($\tau_\text{eff} = 83.6\text{ ms}$) | $1.851^\circ$ | $1.432^\circ$ | **$0.923^\circ$** | **50.1%** | **35.6%** | **$p = 0.03125$** |
| **FR** | **Model C** (2nd-Order LTI) | $\omega_n = 17.26\text{ rad/s}$, $\zeta = 0.759$ ($\tau_\text{eff} = 87.9\text{ ms}$) | $1.850^\circ$ | $1.292^\circ$ | **$0.720^\circ$** | **61.1%** | **44.2%** | **$p = 0.03125$** |
| **BL** | **Model C** (2nd-Order LTI) | $\omega_n = 22.00\text{ rad/s}$, $\zeta = 0.935$ ($\tau_\text{eff} = 85.0\text{ ms}$) | $1.922^\circ$ | $1.350^\circ$ | **$0.918^\circ$** | **52.2%** | **32.0%** | **$p = 0.03125$** |
| **BR** | **Model C** (2nd-Order LTI) | $\omega_n = 13.66\text{ rad/s}$, $\zeta = 0.648$ ($\tau_\text{eff} = 94.9\text{ ms}$) | $2.447^\circ$ | $1.710^\circ$ | **$0.804^\circ$** | **67.1%** | **53.0%** | **$p = 0.03125$** |

*All 44 hardware telemetry files carry explicit provenance (`"execution_mode": "physical_serial_readback"`, `"mock_enabled": false`) and monotonic nanosecond timestamps in [`scripts/h1_benchmark/`](h1_benchmark/). Full multi-baseline comparisons, discrete sample shift tests ($\Delta t = 50.00 \pm 0.88\text{ ms}$), and artifacts are located in [`scripts/results/h2/`](results/h2/).*

#### Physical Closed-Loop Locomotion Verification (Hardware Run v153)
The calibrated 2nd-order observer was deployed directly to the physical robot in **v153** ([`hardware_run_log/v153_cpg_only_2nd_order/README.md`](../hardware_run_log/v153_cpg_only_2nd_order/README.md)):
* **88.2% Reduction in Heading Drift:** Mean yaw drift rate dropped from $+0.93^\circ/\text{s} \to \mathbf{-0.11^\circ/\text{s}}$.
* **21.6% Reduction in Yaw Oscillation:** Yaw rate standard deviation fell from $17.02^\circ/\text{s} \to \mathbf{13.34^\circ/\text{s}}$.
* **40.0% Reduction in Severe Touchdown Shocks:** Foot-slamming acceleration spikes ($>15\text{ m/s}^2$) fell from $10 \to \mathbf{6}$.

---

### Step 5: Floor Locomotion Factorial Trials (H3) — 9 Minutes on 1 Battery Charge
* **Goal:** Determine whether observer consistency between training and deployment significantly improves physical locomotion on a floor track.
* **Single Battery Protocol:**
  * Active walking: 12 trials $\times 15.0\text{ s} = 180\text{ seconds}$ (**3.0 minutes**).
  * Reset time: 30 seconds per trial.
  * Total session: **~9.0 minutes** (well within the battery's 20-minute $>12.0\text{ V}$ window).
* **Commands:**
  ```bash
  # 1. Run the interactive trial manager (guides placement and prompts for tape readings):
  python3 scripts/benchmarks/h3_trial_manager.py

  # 2. Run the 2x2 Factorial ANCOVA partialing out battery voltage decay:
  python3 scripts/benchmarks/h3_statistical_analysis.py
  ```
* **Measurements Entered:**
  * $d_x$: Forward travel distance in meters (from 0.0 m line to front toe).
  * $d_y$: Lateral drift in meters (+ = right, - = left).
  * $\psi$: Heading deviation in degrees (measured with mechanical protractor).
* **Outputs (saved in `scripts/results/h3/`):**
  * `h3_locomotion_trials.jsonl`: Full trial manifest with per-step start/end battery voltages.
  * `h3_ancova_statistical_report.json`: Regression coefficients ($\beta_1, \beta_2, \beta_3, \gamma$), $t$-statistics, $p$-values, and partial $\eta^2$ effect sizes.
  * `h3_locomotion_factorial_results.png`: Publication $2 \times 2$ interaction bar chart and voltage regression line.

---

## 6. Actuator Limits & Kinematics Reference

### 6.1 Servo ID Layout (Board SDK)
* **Front-Left (FL):** Hip = ID 4, Thigh = ID 5, Calf = ID 6
* **Front-Right (FR):** Hip = ID 1, Thigh = ID 2, Calf = ID 3
* **Back-Left (BL):** Hip = ID 10, Thigh = ID 11, Calf = ID 12
* **Back-Right (BR):** Hip = ID 7, Thigh = ID 8, Calf = ID 9

### 6.2 Calibrated Four-Bar Linkage Polynomials (Test 13 OLS Fits)
* **FL Calf Forward Model (PWM $\to$ Degrees):**
  $$q(p) = (7.368486\times 10^{-7})p^3 - (1.127833\times 10^{-3})p^2 + 0.3029763p + 118.9957$$
* **FL Calf Inverse Model (Degrees $\to$ PWM):**
  $$p(\theta) = (-1.692589\times 10^{-4})\theta^3 + (3.957528\times 10^{-2})\theta^2 - 6.740575\theta + 874.9579$$
* **Software Safety Clamps:**
  * FL Calf: $p \in [480, 550]$ PWM ($0.24\text{ rad} \approx 13.7^\circ$ swing soft limit, $480\text{ PWM}$ ground limit).
  * FL Thigh: $p \in [632, 710]$ PWM ($18.7^\circ \approx 0.32\text{ rad}$ stroke).
