# Paper evidence gaps and next steps

> Updated: 2026-11-04<br>
> Purpose: keep paper claims strictly tied to existing artifacts, record completed
> empirical benchmarks, and identify remaining open physical measurements.
> Reflects completed H1 cross-domain evaluation, H2 held-out observer evaluation (commit `4026b01`),
> Step 0 whole-body duration sweep ($N=480$), multi-seed simulation retraining (16 runs),
> and the 36-trial physical locomotion benchmark (`data/from_robot_raw/`).

## Current Status & Diagnostic Progress (2026-11-04)

### What has been completed and verified

1. **Step 0 — Whole-Body Latency Characterization (`data/step0_duration_sweep_all12/`)**:
   - $N=480$ physical step trials across all 12 servos (calves, thighs, hips) sweeping move duration $D \in \{10, 25, 50, 100\}$~ms with 5 repetitions per direction.
   - **Amplitude Clarification:** A nominal step amplitude of $\pm 0.10$~rad was implemented as $\pm 21$ PWM ticks, corresponding to approximately $\pm 0.088$~rad under the 240° driver scale ($1000 / 4.1888 \approx 238.7$ ticks/rad).
   - Global regression: $t_{50\%}(D) = 58.95\,\text{ms} + 0.350 \cdot D$ ($R^2 = 0.454$).
   - Base intercept $t_0$ is uniform across joint groups within $\pm 1.2$~ms ($59.10$~ms calves, $59.96$~ms thighs, $57.78$~ms hips), indicating a common fixed timing component (software framing, serial dispatch, and initial rotor acceleration) rather than an isolated UART wire delay.
   - Clustered sandwich SE ($df=11$) yields 95% CI on slope $\alpha$: $[0.323, 0.377]$; grouped bootstrap ($B=10{,}000$ clusters) yields 95% CI $[0.328, 0.374]$ (intercept 95% CI $[56.5, 61.8]$~ms), firmly bounding response in the hybrid delay regime and refuting pure wire-delay ($\alpha = 0$) and pure linear-ramp ($\alpha = 0.5$) models.
   - At $D=50$~ms, predicted $t_{50\%} = 76.4$~ms and 90% settling time is $107.5$~ms. The fixed 50-ms delay captures approximately 65% of $t_{50\%}$.

2. **H1 — Cross-Domain Actuator Lag & Observer Reconciliation (`scripts/h1_benchmark/`)**:
   - 44 physical benchmark records across all 4 calf joints (FL, FR, BL, BR) replayed in matched Isaac Lab rigid-body simulation without command delay buffer.
   - Symmetrized PWM limits `[450, 550]` and per-joint neutral calibration. Monotonic timestamps ($\Delta t = 49.99 \pm 0.79$~ms).
   - Dynamic profile cross-correlation across 9 dynamic pairs per calf (36 pairs total) reveals hardware register readback lags nominal simulation by: FL $+54.32$~ms, FR $+55.79$~ms, BL $+56.99$~ms, BR $+82.55$~ms (pooled mean $+62.4$~ms). Descriptive step profile lags: $+2.9$~ms (negative) and $+1.1$~ms (positive).
   - Dynamic lag estimates (54–83~ms) and 50-ms observer sample shift represent empirical alignment terms; experiments do not isolate transport delay from sampling phase alignment.

3. **H2 — Held-Out Dynamic Calibration & Observer Construction (`scripts/results/h2/`, commit `4026b01`)**:
   - 5-fold cross-validation selected 2nd-order continuous dynamics (Model C) across all calves ($\omega_n \in [13.68, 21.05]$~rad/s, $\zeta \in [0.649, 0.895]$).
   - Discrete 1-sample (50-ms) shift collapses fitted 1st-order time constants from $\sim 86\text{--}108$~ms to $38.7$~ms (FL), $45.0$~ms (FR), $39.6$~ms (BL) (matching 40-ms nominal filter), while BR remains an outlier at $58.9$~ms.
   - Held-out evaluation on 5 profiles per calf:
     * Nominal 40-ms filter: $1.851^\circ$ (FL), $1.850^\circ$ (FR), $1.922^\circ$ (BL), $2.447^\circ$ (BR).
     * Nominal + 1-sample shift (50 ms): $0.961^\circ, 0.715^\circ, 0.921^\circ, 1.180^\circ$ (48.1%--61.4% error reduction).
     * Per-calf unshifted 2nd-order (Model C): $0.907^\circ, 0.719^\circ, 0.916^\circ, 0.804^\circ$ (51.0%--67.1% error reduction).
     * Deployed FL-derived shared observer ($\omega_n=22.492$~rad/s, $\zeta=0.889$): $0.915^\circ, 0.702^\circ, 0.921^\circ, 1.197^\circ$ (50.6%--62.1% error reduction).
   - Sharing parameters incurs a meaningful penalty on the slower-response BR calf ($1.197^\circ$ vs $0.804^\circ$, a 48.9% increase in MAE).

4. **Multi-Seed Simulation Retraining Benchmark (16 Runs Total)**:
   - 4 arms $\times$ 4 seeds (42, 101, 2026, 31415), 3,000 iterations per run in Isaac Lab.
   - Evaluated as within-environment training convergence (not cross-environment transfer).
   - Arm 4 achieves lowest yaw rate ($0.2083 \pm 0.0130$ vs $0.2299 \pm 0.0058$~rad/s for Arm 1 baseline, a 9.4% reduction) and highest forward velocity tracking reward ($4.756 \pm 0.122$ vs $4.701 \pm 0.079$). Total return slightly lower ($902.8 \pm 26.3$ vs $907.9 \pm 19.8$).
   - Broad domain randomization (Arm 5: $\mathcal{U}[20, 80]$~ms) yields lower return ($846.4 \pm 9.8$) and higher yaw penalty ($-1.050 \pm 0.048$).

5. **36-Trial Physical Hardware Locomotion Benchmark (`data/from_robot_raw/`)**:
   - 4 independent training seeds $\times$ 3 arms (Arm 1, Arm 3, Arm 4) $\times$ 3 repeated physical executions = 12 trials per arm, 36 physical executions total.
   - Replaced earlier single-seed exploratory pilot runs (v154–v156).
   - Standardized 20.0-s runway protocol (400 policy steps at 20 Hz, nominal displacement 4.0 m on 5.0-m runway). Active steady-state evaluation over steps 61..400 (17.0 s, 340 steps).
   - 100% walk survival: 0 falls, 0 stalls, 0 recovery triggers across all 36 trials.
   - **Control Loop Timing Clarification:** Steady-state loop time averaged $6.17\text{--}6.30$~ms (measured from loop start to outbound command publication, with IMU polled in a background thread at ~200 Hz). Policy-loop servo readback was disabled (`servo_readback_poll.enabled = False`); joint states were estimated from recent command history via the software observer. This is physically distinct from the 20.1-ms single-servo read transaction under the deployed ROS driver and does not demonstrate that sequential readback would fit within 50 ms.
   - **Action Rate Smoothing:** Calibrated 2nd-order observer (Arm 4 vs Arm 3) yields a 29.3% reduction in seed-level action rate $\|\Delta a\|$ ($0.487 \pm 0.071$ vs $0.689 \pm 0.148$; paired $t$-test $p = 0.083$, not statistically significant at $\alpha = 0.05$).
   - **Heading Drift Tradeoff:** Arm 4 exhibited 39.9% higher heading drift rate ($3.05 \pm 0.85^\circ$/s vs $2.18 \pm 0.61^\circ$/s; net drift $+51.8 \pm 14.4^\circ$ vs $+37.1 \pm 10.4^\circ$).
   - **Attitude Statistics:** Paired seed-level comparisons did not detect statistically significant differences in Roll RMS ($p = 0.528$) or Pitch RMS ($p = 0.697$). Arm 1 vs Arm 3 Roll RMS paired $p = 0.854$.
   - **Hierarchical Variance Structure:** Within-checkpoint execution repeatability ($\sigma_{\text{within}} \in [6.1^\circ, 6.8^\circ]$) is substantially smaller than between-seed-mean variation ($\sigma_{\text{between}} \in [9.6^\circ, 18.4^\circ]$), with ratios of $3.0\times$ (Arm 1), $1.4\times$ (Arm 3), and $2.1\times$ (Arm 4).
   - **Statistical Power Divergence:** Detecting $\delta = 0.25^\circ$ roll RMS requires $N \approx 62$ matched seeds ($s_d = 0.6889^\circ$); detecting $\delta = 15.0^\circ$ heading drift requires $N \approx 15$ matched seeds ($s_d = 19.0385^\circ$).

---

## Evidence Ledger: Supported Statements vs Limits

| Artifact | Supported Statement | Remaining Gap / Limit |
|---|---|---|
| `data/from_robot_raw/` (36 JSONL files) | 36 physical runway executions across 4 seeds $\times$ 3 arms $\times$ 3 repeated runs. Confirms zero falls, deterministic $6.17\text{--}6.30$~ms control loop (with readback disabled), 29.3% seed-level action rate reduction under Arm 4 ($p=0.083$), 39.9% higher yaw drift rate, and hierarchical variance structure ($\sigma_{\text{between}} > \sigma_{\text{within}}$). Reconciles Table IV and Table V mathematically. | Fixed execution block order `[Arm 1 -> Arm 3 -> Arm 4]` introduced progressive voltage sag ($12.20 \to 12.16 \to 12.12$~V) and potential motor thermal accumulation on Arm 4. Forward velocity ($v_x$) and lateral deflection unmeasured without external motion tracking. IMU gyro dynamic vibration coupling during foot contact uncalibrated. Arm 2 (nominal delay + 2nd-order observer) not physically evaluated. |
| `data/step0_duration_sweep_all12/` | Whole-body duration sweep across all 12 servos ($N=480$ trials). Linear regression $t_{50\%}(D) = 58.95\,\text{ms} + 0.350 \cdot D$ ($R^2=0.454$). Intercept $t_0 = 58.95 \pm 1.2$~ms uniform across joint groups. Slope bounded in hybrid regime ($[0.328, 0.374]$). | Step amplitude commanded as $\pm 21$ PWM ticks ($\approx \pm 0.088$~rad under 240° scale) rather than intended $\pm 0.10$~rad. Intercept $t_0$ combines bus latency and motor acceleration; internal firmware interpolation mechanism not independently isolated. |
| `scripts/h1_benchmark/` & `scripts/results/h1/` | 44 verified physical calf runs paired with matched Isaac Lab simulation replays. Hardware register readback lags nominal simulation by $+54.3\text{--}+82.6$~ms on dynamic profiles. | Stance ground reaction forces not included; internal potentiometer readback, not output-link optical motion tracking. |
| `scripts/results/h2/` | Held-out 4-way baseline evaluation on 5 profiles per calf (commit `4026b01`). 1-sample discrete shift accounts for 48.1%--61.4% error reduction. Shared observer achieves 50.6%--62.1% reduction but incurs a 48.9% MAE penalty on BR outlier. | Unshifted Model C evaluated without shift; model order and timing alignment not cleanly separated. Unloaded bench test. |
| `hardware_run_log/v136/` | Single 1,206-step run (60.9 s), 20 Hz, readback disabled. Monotonic loop interval mean $50.004$~ms, median $49.999$~ms, p95 $52.95$~ms. Phase clock tracked wall time within 4.9 ms over 59.3 s. | Single descriptive run, not a replicated locomotion trial. Superseded for locomotion evaluation by the 36-trial benchmark. |
| `DATA/01_actuator_characterisation/` | Unloaded servo-register sweeps (5.5 Hz median crossing) and step rise times (79.4, 119.8, 80.2 ms). Host RTT test $\approx 20.1$~ms. | Rough first-order estimates ($\approx 2.9\text{--}4.4$~Hz) not reconciled with 5.5-Hz median. None measures loaded link-side motion. |
| `DATA/02_fourbar_linkage/` & `DATA/05_tracking_experiment/` | Sparse manual PWM-to-angle sweeps (7–8 points/leg) and separate static 11-angle ascending check (0.666° cubic MAE). | Manual static ascending check with $\sim 1^\circ$ instrument resolution; sub-degree error below instrument precision. No loaded or dynamic tracking validation. |

---

## Remaining Evidence Gaps & Priority Next Steps

### Completed Benchmarks (Closed)
- [x] **Multi-seed simulation retraining:** 16 runs completed across 4 seeds and 4 arms in Isaac Lab.
- [x] **Whole-body Step 0 duration sweep:** 480 trials across all 12 servos completed and verified.
- [x] **Multi-seed, multi-trial hardware locomotion campaign:** 36 runway trials completed across 4 seeds, 3 arms, and 3 repeated physical executions with standardized 20.0-s protocol and zero manual handling.

### P0 — Remaining Physical Ground Truth Gaps
1. **Independent Forward Velocity and Lateral Deflection Ground Truth:**
   - Onboard wheel odometry is uncalibrated and slippage-prone; forward velocity tracking was not independently measurable.
   - Deploy external motion capture (e.g., OptiTrack, Vicon) or optical laser timing gates on the 5.0-m runway to directly measure ground-truth forward velocity ($|v_x - v_x^\text{cmd}|$) and verify the prespecified 15% velocity tracking threshold.

2. **Output-Link Optical Motion Tracking (Linkage Compliance vs Register Angle):**
   - Register readback $\hat{q}(t)$ measures internal potentiometer voltage, omitting four-bar linkage deflection, joint bushing compliance, and $3^\circ\text{--}5^\circ$ mechanical backlash under stance impact.
   - Synchronize high-speed optical tracking with command timestamps on the lower leg shank to separate motor-potentiometer readback from true output-link kinematics $q(t)$.

### P1 — Methodological and Experimental Controls
3. **Randomized Treatment Ordering:**
   - In the 36-trial campaign, executions followed fixed interleaved blocks `[Arm 1 -> Arm 3 -> Arm 4]`. Arm 4 systematically ran third, facing progressive pack voltage sag ($12.20 \to 12.16 \to 12.12$~V) and potential motor thermal accumulation.
   - Execute a fully randomized trial order across arms and seeds to eliminate ordering, voltage, and thermal confounds.

4. **Completion of 2×2 Factorial Design (Arm 2 on Hardware):**
   - The current study evaluated Arm 1 (nominal delay + 1st-order obs), Arm 3 (50-ms delay + 1st-order obs), and Arm 4 (50-ms delay + 2nd-order obs).
   - Arm 2 (nominal delay + calibrated 2nd-order observer) was omitted, preventing full statistical isolation of delay vs observer main effects and interaction terms. Train and physically deploy Arm 2 to complete the $2\times 2$ factorial matrix.

5. **Dynamic Ground Reaction Force Sensing & Stance Loading:**
   - Actuator observers were identified on an unloaded calibration rig. Dynamic foot ground reaction forces alter effective joint damping and motor load during stance.
   - Instrument feet with synchronized dynamic contact/force sensors to characterize loaded actuator transfer functions.

6. **High-Speed Servo Bus Readback Benchmark:**
   - Benchmark the documented Hiwonder `CMD_MULT_SERVO_POS_READ` (command 21 / `0x15`) protocol on the physical controller board to establish whether bulk register readback can bring full 12-joint polling within the 50-ms cycle.

---

## Per-Run Provenance Standards

For all future hardware trials, maintain an immutable JSON manifest capturing:
- Monotonic timestamps for loop start, CPG update, ONNX inference, and command dispatch.
- Starting and ending pack battery voltage (verified $\ge 12.0$~V).
- Git commit hash and dirty working-tree state of both deployment and training repos.
- Exported ONNX model SHA-256 and observation normalizer configuration.
- Observer parameterization ($\omega_n, \zeta, \tau$).
- Command profiles, runway dimensions, and surface material.
- Operator ID, trial repeat index, and active steady-state window boundaries.
- Sensor polling status (`servo_readback_poll.enabled: False`, IMU thread stats).

## Do Not Claim From Current Data Alone
- That the 29.3% action-rate reduction is statistically significant (paired $p=0.083$ at $N=4$ seeds).
- That observer replacement alone explains the 39.9% higher heading drift in Arm 4 (unmeasured contact asymmetries, gyro vibration coupling, and fixed execution-order voltage sag remain open confounds).
- That the $6.17\text{--}6.30$~ms control loop demonstrates feasibility of direct full-state serial readback (readback was disabled during locomotion).
- That cubic linkage calibration improves closed-loop locomotion (static manual setpoint checks do not establish dynamic walking benefit).
- That a single nominal delay captures full actuator dynamics (Step 0 proves timing includes both a fixed 58.95-ms component and a duration-proportional slope $\alpha = 0.350$).
