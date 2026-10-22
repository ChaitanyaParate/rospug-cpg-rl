# Experimental Implementation Plan: Testing Hypotheses H1–H3 (Audited Protocol)

**Target Paper:** `diagnosing_and_mitigating_sim_to_real_failures_in_low_cost_servo_actuated_quadruped_locomotion.tex`  
**Audit Reference:** `RSS_2027_HARDWARE_DATA_AUDIT.md`  
**Date:** October 2026

---

## 1. Executive Summary & Core Scientific Positioning

This implementation plan establishes a statistically powered, mathematically sound, and experimentally feasible protocol to test the paper's three central hypotheses:
1. **H1 (Observer Domain Mismatch):** Under matched command profiles, command-derived synthetic observer error differs significantly between simulation (Isaac Lab PhysX PD plant) and physical hardware (serial-bus servo + four-bar linkage plant) when both are evaluated against independent joint/linkage ground truth.
2. **H2 (Offline Calibration on Held-Out Profiles):** An observer identified/calibrated via cross-validation strictly on a calibration dataset significantly reduces physical state-estimation error on held-out test profiles (novel frequencies, amplitudes, and gait replays) compared to the nominal 40-ms filter and randomization baselines.
3. **H3 (Locomotion Consequence of Observer Consistency):** In a full $2 \times 2$ factorial experiment (Training Observer $\times$ Deployed Observer) with multiple training seeds, observer consistency significantly affects physical locomotion outcomes (forward distance, heading drift, stability).

---

## 2. Finalized 5-Point Measurement Protocol

```
+----------------------------------------------------------------------------------------------------+
|                                    PRE-REGISTERED MEASUREMENT PROTOCOL                              |
+------------------------------------+---------------------------------------------------------------+
| 1. Ground Truth Measurement        | Hybrid Protocol: 1-time 20 s live optical validation fixture  |
|                                    | (ArUco, <0.20° res) confirming 3rd-order linkage polynomial,  |
|                                    | followed by 40 Hz single-servo serial readbacks for sweeps.   |
| 2. Direct Ethernet SSH & Sync      | Direct Gigabit Ethernet cable; headless SSH (no NoMachine);   |
|                                    | hardware-bus timestamping; zero video file transfers needed.  |
| 3. High-Rate Lag Resolution        | Continuous-time 120 Hz cross-correlation; no 50 ms bins.     |
| 4. Feasible Fractional Matrix      | FL Leg only; DC wall adapter for bench; 132 runs total.       |
| 5. 2x2 Factorial Design for H3     | Train (Nom/Cal) x Deploy (Nom/Cal); 12 trials (9 min runtime) |
|                                    | to fit single battery charge; voltage as ANCOVA covariate.    |
+------------------------------------+---------------------------------------------------------------+
```

### 2.1 Hybrid Ground Truth Measurement Protocol
To eliminate tedious video recording, manual phone file transfers, and audio buzzer post-processing across 132 runs while preserving uncompromising RSS 2027 scientific rigor:

- **Stage 1: Pre-Flight Optical-to-Readback Ground-Truth Calibration (1 Run, 20 Seconds):**
  - **Setup:** A standard USB webcam is connected directly to the PC running Python, pointing at the suspended FL leg with 3 ArUco markers (chassis reference, thigh axis, and lower shank axis).
  - **Live Stream Tracking:** `scripts/validate_optical_vs_readback.py` grabs frames live into RAM via OpenCV (`cv2.VideoCapture`). No video files are recorded to disk.
  - **Concurrent Logging:** During a 20-second multi-frequency chirp, Python logs both the live optical shank angle $q_\text{optical}(t)$ and the raw internal servo potentiometer readback passed through the calibrated 3rd-order polynomial:
    $$q_\text{linkage}^\text{deg} = (7.368\times 10^{-7})p^3 - (1.128\times 10^{-3})p^2 + 0.303p + 118.996$$
  - **Empirical Validation Gates:**
    1. Mean Absolute Error $\text{MAE}(q_\text{optical}, q_\text{linkage}) \le 0.50^\circ$.
    2. Dynamic phase lag difference $|\tau_\text{optical} - \tau_\text{linkage}| \le 3.0\text{ ms}$.
    3. Maximum mechanical compliance/hysteresis $\le 1.2^\circ$.
  - Generates `DATA/optical_vs_readback_validation.json` and a publication validation figure proving that the calibrated polynomial is an accurate ground-truth proxy for the physical linkage.

- **Stage 2: 100% Automated High-Rate Serial Readback (All 132 Bench Sweeps):**
  - Once Stage 1 is locked, the camera is set aside.
  - All 132 bench sweeps execute headlessly via single-servo query on `/dev/rrc`.
  - Because only ONE joint is excited at a time on the bench, querying a single servo takes only **10–12 ms**, enabling a clean **40 Hz readback loop**.
  - Ground truth $q_\text{hw}(t)$ is generated directly on-wire by converting raw servo readbacks through the validated polynomial.
  - Zero video files, zero manual transfers, zero acoustic buzzers.

### 2.2 Direct Ethernet SSH & Sub-Millisecond Hardware Synchronization
- **Direct Gigabit Ethernet Connection:**
  - The robot (Jetson/Pi) is connected directly to the host PC via an RJ45 Ethernet cable (`192.168.149.2` $\leftrightarrow$ `192.168.149.1` or direct DHCP).
  - Completely bypasses NoMachine GUI overhead, eliminating display server latency, desktop compression artifacts, and Wi-Fi packet jitter (<0.2 ms network ping).
  - All operations are conducted via headless terminal SSH (`ssh hiwonder@<robot_ip>`).
- **Hardware Bus Timestamping:**
  - In Stage 2 bench sweeps, command dispatch (`bus_servo_set_position`) and position readback (`bus_servo_read_position`) occur over the exact same serial bus (`/dev/rrc` at 500k baud) within the same Python loop.
  - Command time $t_\text{cmd}$ and readback time $t_\text{read}$ are recorded using monotonic clock timestamps (`time.monotonic()`) at microsecond resolution.
  - This eliminates clock drift and temporal synchronization ambiguity by construction.

### 2.3 High-Rate Continuous Lag Estimation (Sub-50 ms Resolution)
- **The Problem:** Downsampling ground truth to the $20\text{ Hz}$ control rate quantizes all cross-correlations to multiples of $50\text{ ms}$ ($0, 50, 100\text{ ms}$), completely masking continuous $30\text{--}80\text{ ms}$ delays.
- **The Solution:**
  - Interpolate the 40 Hz hardware readback trajectory to a continuous $120\text{ Hz}$ time grid matching simulation physics.
  - Continuous Observer Re-evaluation: Integrate the continuous observer equation $\dot{q}_\text{obs} = \frac{1}{\tau}(u - q_\text{obs})$ at $120\text{ Hz}$.
  - Compute normalized cross-correlation at $120\text{ Hz}$ and apply parabolic peak interpolation to achieve continuous temporal lag resolution ($<2\text{ ms}$).

### 2.4 Coordinate Systems & Clamped Command Envelopes
- **Exact Plant Commands:** All test profiles stay strictly within the deployment software safety clamps to reflect the real deployment plant:
  - **FL Thigh (ID 5):** Commanded range $\subset [632, 710]\text{ PWM}$ ($18.7^\circ \approx 0.32\text{ rad}$ stroke).
  - **FL Calf (ID 6):** Commanded range $\subset [480, 550]\text{ PWM}$ ($0.24\text{ rad} \approx 13.7^\circ$ swing soft limit, $480\text{ PWM}$ ground limit).
- **Bench Amplitudes:**
  - Calf sinusoidal amplitude: $A \le 0.12\text{ rad}$ ($\approx 6.9^\circ$, safely inside clamp limits).
  - Thigh sinusoidal amplitude: $A \le 0.15\text{ rad}$ ($\approx 8.6^\circ$, safely inside clamp limits).
  - Step magnitudes: $\pm 0.08\text{ rad}$ and $\pm 0.12\text{ rad}$.

### 2.5 Feasible Fractional Matrix & Power Control
- **Power Protocol (Adapting to 1 Battery):**
  - **Bench Tests (H1 & H2):** Because the robot is suspended/stationary, it is powered directly via the **12.6V/12V DC wall charger/power adapter** plugged into the wall outlet. This completely avoids draining the single battery, allowing unlimited stationary testing without voltage sag.
  - **Locomotion Tests (H3):** Powered by the single 3S LiPo battery. The trial matrix is compressed so the entire evaluation completes in **under 10 minutes**, well within the battery's 20-minute $>12.0\text{ V}$ operational window.
- **Focal Joint Pair:** Front-Left (FL) leg only (Thigh ID 5, Calf ID 6) as the primary characterization arm; Front-Right (FR) leg tested on a reduced 4-run subset to verify bilateral symmetry.
- **Corrected Stance Loading:**
  - Robot mass: $m = 1.65\text{ kg}$, total weight $W = 16.18\text{ N}$.
  - 4-leg stance load: $25\% \times 16.18\text{ N} = \mathbf{4.05\text{ N}}$ (mass equivalent $\approx 413\text{ g}$).
  - 2-leg trot stance load: $50\% \times 16.18\text{ N} = \mathbf{8.09\text{ N}}$ (mass equivalent $\approx 825\text{ g}$).
- **Profile Inventory per Joint (11 Profiles):**
  - Frequencies: $0.5, 1.5\text{ Hz}$ (Train/Cal) and $1.0, 3.0\text{ Hz}$ (Held-out Test) $\times$ 2 amplitudes ($0.08, 0.12\text{ rad}$) = 8 profiles.
  - Step responses: $+0.10\text{ rad}, -0.10\text{ rad}$ = 2 profiles.
  - Gait replay: $10\text{ s}$ walking trajectory from v137 = 1 profile.
- **Total Test Runs:**
  $11\text{ profiles} \times 2\text{ loads (unloaded, 4.05 N)} \times 3\text{ repeats} = 66\text{ runs/joint} \times 2\text{ joints} = \mathbf{132\text{ runs total}}$ (~3.0 hours bench execution on DC wall power).

---

## 3. Implementation Plan for Hypothesis H1 (Observer Domain Mismatch)

> **Hypothesis H1:** Command-derived observer error differs significantly between simulation and hardware under matched command profiles.

```mermaid
flowchart TD
    CMD["Matched Profiles u(t)<br>(Sinusoids, Steps, Gait Replay)"] --> SIM["Isaac Lab Simulation<br>(RospugEnvDirect exact code path)"]
    CMD --> HW["Physical Hardware Rig<br>(Regulated 12.0V Bench Supply)"]
    SIM --> OBS_SIM["Sim Observer q_obs_sim<br>(Filters delayed targets: 25-50ms)"]
    SIM --> PHYS_SIM["PhysX Ground Truth q_sim"]
    HW --> OBS_HW["HW Observer q_obs_hw<br>(Filters immediate commands)"]
    HW --> OPT_HW["40 Hz Serial Readbacks q_hw<br>(Converted via 3rd-order polynomial)"]
    OBS_SIM & PHYS_SIM --> ERR_SIM["Sim Lag tau_sim & MAE_sim"]
    OBS_HW & OPT_HW --> ERR_HW["HW Lag tau_hw & MAE_hw"]
    ERR_SIM & ERR_HW --> TOST["Equivalence Test (TOST)<br>Margin = +-15 ms"]
```

### 3.1 Non-Trivial Statistical Protocol
- **Primary Metric:** Output-link temporal phase lag difference on the primary joint (FL Calf):
  $$\Delta \tau_\text{lag} = \tau_\text{lag}^\text{hw} - \tau_\text{lag}^\text{sim}$$
- **Pre-Registered Equivalence Margin:** $\delta = \pm 15.0\text{ ms}$ (less than one-third of a 50 ms control step).
- **Two One-Sided Tests (TOST):**
  - $H_{01}: \Delta \tau_\text{lag} \le -15\text{ ms}$
  - $H_{02}: \Delta \tau_\text{lag} \ge +15\text{ ms}$
  - Rejection of both at $\alpha = 0.05$ demonstrates equivalence within the margin. If rejected, report Cohen's $d$ effect size and 95% BCa bootstrap confidence intervals.
- **Secondary Metrics:** Signed bias ($^\circ$) and MAE ($^\circ$) reported as exploratory with Benjamini-Hochberg FDR correction ($q = 0.05$).

### 3.2 Exact Simulation Code Path Synchronization
- The simulation benchmark script directly imports `rospug_env.py` and `rospug_env_cfg.py` from `/home/chaitanya/rospug`.
- Executes the exact training environment code path:
  - Control decimation: 6 at $dt = 1/120\text{ s}$ ($50\text{ ms}$ step).
  - Latency randomization buffer: `ctrl_delay_range_ms = (25.0, 50.0)` sampled on reset.
  - Observer update: filters `delayed_target_pos` with $\alpha = 0.05 / (0.04 + 0.05) = 0.556$.
  - Plant: PhysX rigid-body simulation with tuned PD joint drive.

---

## 4. Implementation Plan for Hypothesis H2 (Calibrated Observer on Held-Out Profiles)

> **Hypothesis H2:** An observer calibrated on separate hardware data significantly reduces physical state-estimation error on held-out profiles compared to the nominal 40-ms filter and randomization baselines.

### 4.1 Unconstrained System Identification & Cross-Validation
- **Model Selection Protocol (Nested in Calibration Set Only):**
  - **Candidate Model A (Tuned 1st-Order):** $q[k] = (1-\alpha)q[k-1] + \alpha\,u[k]$, optimizing continuous parameter $\tau > 0$.
  - **Candidate Model B (Delay + 1st-Order):** $q[k] = (1-\alpha)q[k-1] + \alpha\,u[k - d]$, optimizing transport delay $d \in [0, 150]\text{ ms}$ and $\tau > 0$.
  - **Candidate Model C (2nd-Order LTI):** Discretized continuous transfer function $H(s) = \frac{\omega_n^2}{s^2 + 2\zeta\omega_n s + \omega_n^2}$, optimizing $\omega_n, \zeta$.
  - **Candidate Model D (Linkage-Compensated Observer):** Observer incorporating the four-bar cubic polynomial into the target mapping before filtering.
- **Selection Criterion:** 5-fold cross-validation on the Calibration Dataset ($0.5, 1.5\text{ Hz}$ sinusoids + steps) minimizing validation RMSE. The winning model architecture and its fitted parameters are **frozen**.

### 4.2 Single-Pass Evaluation on Held-Out Test Set
- The frozen calibrated model is evaluated **once** on the Held-Out Dataset ($1.0, 3.0\text{ Hz}$ sinusoids + $10\text{ s}$ gait replay) under both unloaded and stance-loaded ($4.05\text{ N}$) conditions.
- **Baselines for Comparison:**
  1. Baseline 1: Nominal fixed 40-ms observer ($\tau = 40\text{ ms}$).
  2. Baseline 2: Observer with randomized time constant ($\tau \sim \mathcal{U}[25, 55]\text{ ms}$).
- **Success Criterion:** Calibrated observer achieves a statistically significant reduction in held-out MAE and RMSE relative to both baselines ($p < 0.05$ via paired Wilcoxon signed-rank test).

---

## 5. Implementation Plan for Hypothesis H3 (Locomotion Consequence of Observer Consistency)

> **Hypothesis H3:** Observer consistency between policy training and deployment significantly alters locomotion performance when other settings are strictly controlled.

### 5.1 $2 \times 2$ Factorial Experimental Design

```
                     +---------------------------------------+---------------------------------------+
                     | Deploy: Nominal Observer (O_nom)      | Deploy: Calibrated Observer (O_cal)   |
+--------------------+---------------------------------------+---------------------------------------+
| Train: Nominal     | Cell 1: CONSISTENT NOMINAL            | Cell 2: INCONSISTENT DEPLOY-UPGRADE   |
| (O_nom, 40ms)      | (Status Quo Baseline)                 | (Deploy-only replacement)             |
+--------------------+---------------------------------------+---------------------------------------+
| Train: Calibrated  | Cell 3: INCONSISTENT SIM-UPGRADE      | Cell 4: CONSISTENT CALIBRATED         |
| (O_cal, from H2)   | (Sim-only upgrade)                    | (Full matched consistency)            |
+--------------------+---------------------------------------+---------------------------------------+
```

- **Two-Way ANOVA with Voltage Covariate (ANCOVA):**
  $$\text{Performance} = \mu + \beta_\text{train} + \beta_\text{deploy} + (\beta_\text{train} \times \beta_\text{deploy})_\text{consistency} + \gamma\,V_\text{battery} + \epsilon$$
  - Adding battery voltage $V_\text{battery}$ as a continuous covariate statistically controls for and partials out the effect of battery voltage discharge across trials.
- **Replication Scaled to 1 Battery (20-Minute Window):**
  - **Total Trials:** 4 cells $\times$ 3 replicates per cell = **12 trials total**.
  - **Timeline:** Each trial takes $15.0\text{ s}$ of walking + $30\text{ s}$ reset = $45\text{ s}$ per trial.
  - **Total Session Time:** $12 \times 45\text{ s} = \mathbf{9.0\text{ minutes}}$ of power-on time!
  - Fits easily within the single battery's 20-minute $>12.0\text{ V}$ window on a single fresh charge.
- **Training Setup:**
  - 1 model trained for $O_\text{nom}$ (evaluated across 3 test trials in Cell 1 and Cell 2).
  - 1 model trained for $O_\text{cal}$ (evaluated across 3 test trials in Cell 3 and Cell 4).

### 5.2 Locomotion Protocol & External Ground Truth
- Flat $4.5\text{ m} \times 1.5\text{ m}$ track on low-pile rubber matting.
- Commanded forward velocity: $v_x^\text{cmd} = 0.20\text{ m/s}$.
- Trial timeout: **$15.0\text{ s}$** ($300\text{ steps}$ @ 20 Hz).
- Nominal travel distance = $0.20\text{ m/s} \times 15.0\text{ s} = 3.0\text{ m}$, leaving $1.5\text{ m}$ of run-out/stopping margin.
- **Independent Ground Truth (No On-Board Proxies):**
  - **Forward Distance ($d_x$) & Lateral Drift ($d_y$):** Measured via millimeter floor grid tape and physical tape measure from start line to final resting toe/chassis position.
  - **Heading Drift ($|\dot{\psi}|$):** Measured via a mechanical angle protractor on the floor against the starting grid.
  - **Fall / Failure Criteria:** Pre-defined threshold: roll or pitch tilt exceeding $\pm 30^\circ$, or chassis touching the floor before $15\text{ s}$.

---

## 6. Pre-Built Automation Scripts in `scripts/`

The complete execution toolchain is fully implemented and ready in the repository:

| Script | Purpose |
| :--- | :--- |
| [`scripts/validate_optical_vs_readback.py`](file:///home/chaitanya/rospug-cpg-rl/scripts/validate_optical_vs_readback.py) | 20 s live webcam validation of the 3rd-order linkage polynomial against ArUco optical truth. |
| [`scripts/h1_sim_benchmark.py`](file:///home/chaitanya/rospug-cpg-rl/scripts/h1_sim_benchmark.py) | Executes matched command profiles in Isaac Lab PhysX simulation with exact 25–50 ms delay & observer. |
| [`scripts/h1_hw_benchmark.py`](file:///home/chaitanya/rospug-cpg-rl/scripts/h1_hw_benchmark.py) | Runs bench sweeps headlessly at 20 Hz with 40 Hz single-servo serial readbacks over direct Ethernet SSH. |
| [`scripts/h1_compare_and_test.py`](file:///home/chaitanya/rospug-cpg-rl/scripts/h1_compare_and_test.py) | Upsamples sim and hardware to 120 Hz, computes continuous phase lag, and runs the TOST equivalence test. |
| [`scripts/h2_calibrate_observer.py`](file:///home/chaitanya/rospug-cpg-rl/scripts/h2_calibrate_observer.py) | Runs 5-fold cross-validation across Models A–D on calibration set, selects and freezes the optimal observer. |
| [`scripts/h2_evaluate_held_out.py`](file:///home/chaitanya/rospug-cpg-rl/scripts/h2_evaluate_held_out.py) | Evaluates frozen model on held-out dataset against nominal 40-ms and randomized baselines. |
| [`scripts/h3_trial_manager.py`](file:///home/chaitanya/rospug-cpg-rl/scripts/h3_trial_manager.py) | Generates randomized trial order for the 12 walking tests and logs run manifests with battery voltage. |
| [`scripts/h3_statistical_analysis.py`](file:///home/chaitanya/rospug-cpg-rl/scripts/h3_statistical_analysis.py) | Ingests physical floor tape measurements and performs ANCOVA with voltage covariate. |
