# DATA — ROSPug CPG-RL Paper Dataset Index

> Organised: 2026-09-09 | Last updated: 2026-11-04 (Multi-Seed Hardware Benchmark Synchronisation)
> **Dataset Status Update (2026-11-04 — Post-Benchmark Standards):**
> 1. **36-Trial Multi-Seed Hardware Locomotion Benchmark (§03, §11):** Completed across 4 independent training seeds (42, 101, 2026, 31415) $\times$ 3 configurations (Arm 1 Baseline, Arm 3 Fixed 50ms Delay + 1st-ord obs, Arm 4 Fixed 50ms Delay + Calibrated 2nd-ord obs) $\times$ 3 repeated physical executions ($N=36$ physical trials total, `data/from_robot_raw/`). Standardized 20.0-s runway protocol, 0 falls/recoveries across all 36 trials. Steady-state loop time averaged $6.17\text{--}6.30$~ms (measured from loop start to outbound command publication, with IMU polled in a background thread at ~200 Hz; policy-loop servo readback disabled, joint states software-estimated via observer). Arm 4 yields a 29.3% reduction in seed-level action rate $\|\Delta a\|$ ($0.487 \pm 0.071$ vs $0.689 \pm 0.148$, paired $p=0.083$, not statistically significant at $\alpha = 0.05$), accompanied by 39.9% higher heading drift rate ($3.05 \pm 0.85^\circ$/s vs $2.18 \pm 0.61^\circ$/s). Paired attitude comparisons detect no significant differences (Roll RMS $p=0.528$, Pitch RMS $p=0.697$). Between-seed variation in heading drift exceeds within-checkpoint repeatability ($\sigma_{\text{between}}/\sigma_{\text{within}} \in [1.4, 3.0]$). Supersedes earlier single-seed pilot runs (v154–v156).
> 2. **Step 0 Whole-Body Duration Sweep (§10):** Completed across all 12 physical servos ($N=480$ step trials, `data/step0_duration_sweep_all12/`). Nominal step amplitude of $\pm 0.10$~rad was implemented as $\pm 21$ PWM ticks, corresponding to approximately $\pm 0.088$~rad under the 240° driver scale ($1000 / 4.1888 \approx 238.7$ ticks/rad). Measured 50% rise time follows $t_{50\%}(D) = 58.95\,\text{ms} + 0.350 \cdot D$ ($R^2 = 0.454$). The base intercept $t_0 = 58.95$~ms is uniform across joint groups within $\pm 1.2$~ms ($59.10$~ms calves, $59.96$~ms thighs, $57.78$~ms hips). Grouped bootstrap ($B=10{,}000$ clusters) yields 95% CI $[0.328, 0.374]$ (intercept 95% CI $[56.5, 61.8]$~ms), firmly bounding the slope in the hybrid delay regime.
> 3. **H1 Cross-Domain Actuator Lag (§09):** Completed across all four calf actuators ($N=44$ matched profile pairs, `scripts/h1_benchmark/` vs Isaac Lab simulation). Hardware phase lag exceeds nominal simulation by a dynamic pooled mean of $+62.4$~ms (FL $+54.3$~ms, FR $+55.8$~ms, BL $+57.0$~ms, BR $+82.6$~ms).
> 4. **H2 Held-Out Dynamic Calibration & Fair Ablation (§09):** On five held-out profiles per calf (commit `4026b01`), a 50-ms sample shift accounts for 48.1%–61.4% of error reduction. Per-calf unshifted 2nd-order models achieve 51.0%–67.1% reduction ($0.719^\circ\text{--}0.916^\circ$ MAE). The deployed FL-derived shared observer ($\omega_n=22.492$~rad/s, $\zeta=0.889$) achieves 50.6%–62.1% reduction, but incurs a 48.9% MAE penalty on the slower-response BR outlier ($1.197^\circ$ vs $0.804^\circ$).
> 5. **Multi-Seed Simulation Retraining Benchmark (§05):** 16 runs completed across 4 seeds and 4 arms in Isaac Lab (3,000 iterations/run). Within-environment convergence benchmark: Arm 4 achieves lowest straight-line yaw rate ($0.2083 \pm 0.0130$~rad/s, a 9.4% reduction) and highest forward velocity reward ($4.756 \pm 0.122$), with total return $902.8 \pm 26.3$ vs $907.9 \pm 19.8$ for Arm 1.
> Data are indexed by source file; not every legacy measurement has a verified source-code commit or immutable run manifest. See `MISSING_DATA.md` before citing results.
> **Symlinked files** (model checkpoints, TFEvents) point into ~/rospug/logs/ — do not move that directory.
> **Manuscript scope (2026-10-23):** the code-derived simulation delay is a
> previous-command mixture with ratio `r ~ U(0.33, 0.80)` at a 50-ms control
> period, i.e. an effective 16.5–40-ms command delay. The same mixed target is
> sent to the simulated actuator and used by the command-history observer; this
> is ordinary command-delay randomization, not evidence of an observer-only
> mismatch. The key unmeasured quantity is real command-to-link motion delay.
> The 2.7-Hz filter calculation, 5.5-Hz coarse-grid unloaded servo-register
> crossing, and roughly 2.9-Hz thigh step-response estimate use different
> measurement chains and do not establish a bandwidth mismatch. Static linkage checks are
> secondary and resolution-limited; the unexplained 755-ms record interval is a
> separate safety issue.
> **Paper evidence update (2026-10-19):** Use `MISSING_DATA.md` as the current
> claim/evidence and experiment-priority checklist. The v136 deployment log
> (`hardware_run_log/v136/pug_rl_20230302_210401.jsonl`) provides 1,205
> monotonic loop-start intervals (mean 50.004 ms, median 49.999 ms, nearest-rank p95 52.947 ms, range
> 29.52–73.42 ms; no intervals over 100 ms) in one 60.3-s run. This is a single
> descriptive run, not a replicated timing or locomotion result. Its 60.899-s
> metadata duration includes final loop work and the ~627-ms final rate sleep;
> the 60.255-s first-to-last loop-start span excludes that tail. The calibration README below also distinguishes the 11
> commanded-angle mapping targets from the separate 7–8-point PWM linkage
> sweeps; the reported 0.666° cubic error comes from a separate static ascending
> setpoint check, but is below the approximately 1° manual reading resolution.
> During 1,185 active CPG phase-update intervals, the v136 mean wall interval
> was 50.004 ms; 59.250 s nominal phase elapsed versus 59.255 s wall time
> (about 4.9 ms slow over that one active run). Instantaneous intervals varied,
> and this does not establish physical footfall frequency or a causal gait effect.
> Reproduce timing/source summaries with `python3 DATA/analyze_hardware_log_timing.py <JSONL>`.
> **Training/configuration note (2026-10-21):** This index and its per-run summaries are historical records, not current training specifications. The current training README and live Isaac Lab source describe the active setup; this deployment repository does not version the companion training code. Verify the exact training revision and saved configuration attached to any checkpoint before comparing it with a hardware run. Contact/slip and clearance diagnostics based on simulated geometry are estimates, not force-sensor or hardware measurements. Do not rewrite archived run summaries as if they used a later environment.

---

## Directory Structure

```
DATA/
├── README.md                              ← This file (index)
├── MISSING_DATA.md                        ← Gap log (what has not been collected yet)
├── analyze_hardware_log_timing.py         ← Reproducible JSONL loop/phase timing summary
├── v136_timing_summary.json               ← Generated summary for the v136 hardware log
│
├── 01_actuator_characterisation/          § Servo bandwidth, step response, backlash (unloaded)
├── 02_fourbar_linkage/                    § Four-bar PWM→angle curves + hysteresis (all 4 legs)
├── 03_hardware_runs/                      § Hardware deployment telemetry & archived pilots
│   ├── (Primary 36-trial benchmark logs in data/from_robot_raw/)
│   ├── v154_arm1_baseline/                   Archived Pilot (Arm 1, seed 101, 1st-order obs) — superseded
│   ├── v155_arm4_treatment/                  Archived Pilot (Arm 4, seed 101, 2nd-order obs) — superseded
│   ├── v156_arm3_observer_comparison/        Archived Pilot (Arm 3, seed 101, confounded by runway overrun)
│   ├── v49_first_rl_walk/                    Run 36 model_3500 — 55.1s, 24.4 Hz, 83% vx tracking
│   ├── v50_mitigation_test/                  Run 36 model_3500 — 47.4s, 24.1 Hz, mitigation test
│   ├── v51_model4000_run3/                   Run 43 — circling persisted (hip attractor)
│   ├── v52_model4000_run4/                   Run 43 — scale clamping test (circling unchanged)
│   ├── v53_model4000_run5/                   Run 43 — runtime hip cap test (circling unchanged)
│   └── v54_new_model_run1/                   Run 43 — bus chatter root-caused (gyro median fix)
│   (v55–v136 logs in hardware_run_log/ — later runs are summarized below and in MISSING_DATA.md)
├── 04_open_loop_runs/                     § CPG-only hardware runs (no RL policy)
│   ├── v44_stable_trot_walk/                 First stable trot (1158 steps) + walk (1044 steps)
│   └── v45_duty_factor_aligned/              Duty factor fix verification (no flight phase)
├── 05_training_runs/                      § Isaac Lab training runs (params + symlinks)
│   ├── run36_anti_spin/                      2026-09-03, rew_scale_yaw_drift=-30, DR_STAGE=0
│   ├── run37_model4000/                      2026-09-08, DR Stage 2, 8-dim residual (archived)
│   ├── run44_pmtg_16dim/                     PMTG 16-dim absolute amplitudes (archived)
│   ├── run44.1_pmtg_symmetry_fix/            Stance pitch bug fix, symmetric calf bounds, ep_len=550+
│   ├── run44.2_pmtg_diag_asym/               Calf added to diag_asym penalty, -5.0 scale
│   └── run44.3_fresh_scratch/                Fresh from scratch: 12-dim, clip=0.2, lr=1e-3, hip=-0.5
├── 05_tracking_experiment/                § Static calf mapping readings (linear vs. cubic, 4 legs)
├── 06_obs_normaliser/                     § Observation normaliser (mean/var, 56-dim, post v62)
├── 07_tensorboard_exports/                § TensorBoard scalars as CSV (1482 + 1014 rows)
│   ├── run36_anti_spin/
│   └── run37_model4000/
└── 08_legacy_sb3_evals/                   § MuJoCo/SB3 evaluation curves (.npz) — archived
```

---

## Canonical Physical Locomotion Dataset (`data/from_robot_raw/`)

The primary physical hardware locomotion dataset resides in [`data/from_robot_raw/`](../data/from_robot_raw/):
- **36 physical JSONL logs**: 3 arms $\times$ 4 training seeds ($42, 101, 2026, 31415$) $\times$ 3 repeated physical executions per arm/seed.
- **Protocol**: Standardized 20.0-s duration (400 steps @ 20 Hz, nominal displacement 4.0 m on 5.0-m runway).
- **Evaluation Window**: Steady-state active window over steps 61..400 (17.0 s, 340 steps), discarding initial 3.0 s acceleration ramp.
- **Fall Rate**: 0 falls, 0 stalls, 0 emergency recovery triggers across all 36 trials.
- **Summary**: Full tabular breakdowns and statistical reconciliation given in §03 and §11 below.

---

## §01 — Actuator Characterisation

**Source:** `scripts/calibration/hw_characterisation.json`

| File | Description |
|---|---|
| hw_characterisation_all_tests.json | All 20 hardware characterisation tests |
| Actuator_bandwidth.json | Test 21: Frequency sweep under 12-servo bus contention (robot suspended) |

### Test Index

| Key | Test | Key Result |
|---|---|---|
| test6_bode_hip/thigh/calf | Bode sweep | -3 dB = 5.5 Hz (UNLOADED) |
| test7_step_hip/thigh/calf | Step response | Rise 78–120 ms, settle 222–237 ms |
| test8_rtt | RTT | mean=21ms, p5–p95=17–31ms |
| test9_backlash_hip/thigh | Internal servo backlash | 0.00021 rad |
| test9_backlash_calf | Internal servo backlash | 0.00168 rad |
| test9_backlash_linkage | ⚠️ STUB — value=0 | Real data is in §02 |
| test10_imu | IMU static noise | Y-accel bias +0.589 m/s², gyro noise |
| test12_electrical | Voltage sag | 50–170 mV under 12-servo hold |
| test13_fourbar | Four-bar → see §02 | |
| test15_friction | Static/dynamic friction | |

> Test 6 is an unloaded single-servo sweep. Test 21 adds 12-servo bus contention while the robot remains suspended; this is not mechanical loading during stance or locomotion. Its coarse-grid median is 5.5 Hz (range 3.5–6.5 Hz); repeatability and uncertainty are not available.

> **Observer, delay, and measurement interpretation (2026-10-23):** the 2.7-Hz value is the
> modeled cutoff of the command-history observation filter, not the simulated
> robot's actuator bandwidth. The filter is used in both Isaac Lab and hardware
> deployment. The relevant sim-to-real test is its error against true simulated
> joint state versus its error against synchronized physical joint/link state.
> Those paired measurements have not been run. The current Isaac Lab robot
> config uses `ActuatorNetMLPCfg` (torque prediction), with effort limit 2.94,
> velocity limit 10.47 rad/s, armature 0.01, friction 0.05, and separately
> randomized previous-command mixture `r ~ U(0.33, 0.80)` at `dt=50 ms`;
> because the applied target is `(1-r)*current + r*previous`, the effective
> delay is 16.5–40 ms. The same mixed target is sent to the simulated actuator
> and filtered by the observer, so describe this as randomized command/plant
> delay, not an observer-only mismatch. Deployment filters the current command;
> code comparison alone does not establish a sim-to-real observer error. The
> physical command-to-link delay remains unmeasured. The actuator entry has no
> explicit PD stiffness/damping gains; preserve the exact network, data,
> simulation step, and config when reporting simulated response.
>
> The observer's continuous-equivalent time constant is 61.6 ms, corresponding
> to an estimated 10–90% rise near 135 ms. Servo-register step rises are 79.4 ms
> (hip), 119.8 ms (thigh), and 80.2 ms (calf); crude `0.35 / rise_time`
> estimates are about 4.4, 2.9, and 4.4 Hz. The thigh estimate is near 2.7 Hz,
> so the separate 5.5-Hz coarse-grid median is not a secure two-fold contrast.
> Blocking reads (~20-ms RTT), absent raw timestamps, coarse frequency spacing,
> and possible rate limitation need investigation; do not headline the 5.5-Hz
> figure as the physical actuator bandwidth.
>
> The separate RTT test recorded 300 transactions at 10.974 V: mean 20.10 ms,
> p95 23.18 ms, maximum 40.44 ms. This is a host request/reply round trip, not
> command-to-motion delay. In SDK `bus_servo_read_and_unpack` (lines 467–479),
> there is no fixed sleep; it blocks on a reply queue with a 100-ms timeout.
> That wait includes software/controller/serial behavior and does not isolate
> UART wire time. The unloaded frequency sweep was recorded at 12.061 V; the
> lower RTT-test voltage can slow servo motion, so those results are not a
> voltage-matched comparison. At 20.1-ms mean RTT, twelve serialized reads would take about 241 ms, beyond
> the 50-ms control period. The checked ROS node and SDK issue individual
> serialized requests and do not use a bulk-position read. Hiwonder's
> [controller protocol](https://docs.hiwonder.com/projects/Bus-Servo-Controller/en/latest/docs/2.Bus_Servo_Controller_Secondary_Development.html)
> does document `CMD_MULT_SERVO_POS_READ` (command 21 / `0x15`) to query
> multiple positions in one controller request. Compatibility with the ROSPug
> board/firmware and actual latency/reliability are untested. Do not claim
> protocol-level infeasibility until this is benchmarked on the robot. The
> current round-robin implementation reads one servo per step (about 0.6 s
> between reads of an individual servo at 20 Hz).
>
> **Planned observer-policy baselines (not run):** compare a fixed/calibrated
> observer with training-time randomization of the observer time constant and
> a recurrent or explicitly time-aware policy. Weddington et al.'s full paper
> already compares MLP/LSTM/GRU/Transformer policies, synthetic PD observations,
> a learned per-joint servo MLP, and noisy-versus-zeroed joint-state channels
> on Mini Pupper 2; it reports 76-ms transport delay. These are prior art, not
> novelty claims for this project. The candidate distinction to test is paired
> observer-error measurement against true simulated state and externally
> measured four-bar output, followed by a controlled gait test. See
> [the full text](https://arxiv.org/html/2607.26434). Match training budgets,
> seeds, checkpoint provenance, and external sensing. These studies have not
> been run.

### Prospective observer experiment (not run)

1. **H1 — Cross-domain observer error:** apply matched command profiles in
   simulation and hardware. Compare the command-history estimate with true
   simulator joint state and synchronized external physical linkage state.
   Report per-joint signed error, bias, MAE, temporal lag, and uncertainty.
2. **H2 — Calibration generalization:** fit observer dynamics on calibration
   profiles only, then evaluate on held-out profiles across frequencies and
   amplitudes, known supply voltages, and feasible representative loads.
3. **H3 — Locomotion consequence:** after verifying checkpoint, normalizer, and
   training provenance, compare controlled training/deployment observer
   conditions. Measure forward distance, heading error, velocity tracking,
   falls, and recovery, reporting every trial and uncertainty.

Use training-time observer-time-constant randomization and a recurrent or
time-aware policy as explicit baselines. Match training budgets, independent
seeds, sensing, and non-treatment settings. A null or adverse result is useful.
The three hypotheses remain prospective; no correction or walking benefit is
established. Keep the 755-ms record interval in the timing/safety audit only.
Keep sparse static calibration outside the central argument unless repeated,
higher-resolution dynamic measurements make it necessary to quantify observer
error.

---

## §02 — Four-Bar Linkage

**Source:** `scripts/calibration/hw_characterisation_angles.json`

| File | Description |
|---|---|
| fourbar_pwm_angle_curves_all4legs.json | PWM→angle ascending+descending, hysteresis_deg, cubic poly coefficients for FL/FR/BL/BR |

- Global MAE of cubic mapping: **0.666°** (separate static ascending setpoint check; manual reading resolution approximately 1°)
- Direction-dependent branch differences: **3–5°** maximum sampled values in the sparse PWM sweep; not directly comparable to the single-direction 0.666° M1 setpoint check
- ⚠️ test9_backlash_linkage in hw_characterisation.json is a stub (=0). True linkage play lives here.
- ❌ Repeated, randomized, bidirectional, loaded, or continuous tracking validation is not yet done; M1 is one ascending manual setpoint check.

---

## §03 — Hardware RL Runs

### 36-Trial Multi-Seed Hardware Locomotion Benchmark (`data/from_robot_raw/`) — Primary Evaluation

The primary physical hardware locomotion dataset comprises **36 physical executions** on the ROSpug quadruped (20-Hz control loop, 50-ms step period, Jetson Nano CPU ONNX Runtime):
- **Design Structure**: 3 experimental arms $\times$ 4 independent training seeds ($s \in \{42, 101, 2026, 31415\}$) $\times$ 3 repeated physical executions per arm/seed ($N=12$ trials per arm).
- **Runway & Duration Protocol**: Standardized 20.0-s duration (400 policy steps @ 20 Hz, nominal displacement 4.0 m on straight 5.0-m rubber runway with 1.0-m safety buffer).
- **Active Steady-State Window**: Steps 61..400 (17.0 s, 340 policy steps), discarding initial 3.0 s of gait initiation and velocity ramp.
- **Interleaving & Thermal Controls**: Interleaved seed blocks ($[\text{Arm 1} \to \text{Arm 3} \to \text{Arm 4}]$ per seed) separated by mandatory 60-second motor cooldown windows. Pack voltage verified before each trial ($V_\text{pack} \ge 12.0$~V; starting voltages averaged $12.20 \pm 0.13$~V for Arm 1, $12.16 \pm 0.11$~V for Arm 3, $12.12 \pm 0.09$~V for Arm 4).
- **Fall Rate**: 0 falls, 0 stalls, 0 emergency recovery triggers across all 36 trials.

#### Execution-Level Aggregates ($N=12$ Trials per Arm, Table IV in Paper)

Values are sample mean $\pm$ sample SD across all 12 physical executions per arm ($ddof=1$):

| Metric | Arm 1 (Nominal Baseline) | Arm 3 (Fixed 50 ms Delay) | Arm 4 (50 ms + 2nd-Order Obs) |
|---|:---:|:---:|:---:|
| **Training Delay** | $\mathcal{U}[16.5\text{--}40]$\,ms | Fixed 50\,ms | Fixed 50\,ms |
| **Deployed Observer** | 1st-Order Nominal ($\tau=40$\,ms) | 1st-Order Nominal ($\tau=40$\,ms) | Calibrated 2nd-Order ($\omega_n=22.492, \zeta=0.889$) |
| **Start Voltage ($V_\text{pack}$)** | $12.20 \pm 0.13$\,V | $12.16 \pm 0.11$\,V | $12.12 \pm 0.09$\,V |
| **Roll RMS (°)** | $2.97 \pm 0.79$ | $2.90 \pm 0.88$ | $3.15 \pm 0.68$ |
| **Peak Roll (°)** | $6.11 \pm 1.03$ | $6.02 \pm 1.08$ | $6.42 \pm 0.85$ |
| **Pitch RMS (°)** | $2.19 \pm 0.19$ | $2.25 \pm 0.45$ | $2.16 \pm 0.24$ |
| **Pitch Mean (°)** | $-0.64 \pm 0.89$ | $-0.16 \pm 1.18$ | $+0.12 \pm 0.86$ |
| **Pitch Fluctuation SD (°)** | $1.92 \pm 0.11$ | $1.98 \pm 0.22$ | $2.00 \pm 0.15$ |
| **Yaw Drift Rate (°/s)** | $2.07 \pm 1.02$ | $2.18 \pm 0.61$ | $3.05 \pm 0.85$ |
| **Net Heading Drift (°)** | $+35.13 \pm 17.40$ | $+37.11 \pm 10.42$ | $+51.77 \pm 14.44$ |
| **Action Rate $\|\Delta a\|$** | $0.685 \pm 0.140$ | $0.689 \pm 0.135$ | $\mathbf{0.487 \pm 0.067}$ |
| **ORT Inference (ms)** | $0.34 \pm 0.03$ | $0.35 \pm 0.05$ | $0.33 \pm 0.02$ |
| **Loop Time (ms)** | $6.17 \pm 0.11$ | $6.25 \pm 0.14$ | $6.30 \pm 0.07$ |

*Note on Control Loop Measurement:* The $6.17\text{--}6.30$~ms loop time is measured from loop start to the completion of outbound servo command publishing, using IMU state polled asynchronously at ~200 Hz in a background thread. Policy-loop servo readback polling was disabled in all 36 trials (`servo_readback_poll.enabled = False`). This measurement is distinct from the 20.1-ms single-servo read transaction under the deployed ROS driver and does not show that full sequential readback (12 servos $\approx 241$~ms) would fit within the 50-ms budget.

#### Seed-Level Breakdown ($N=4$ Seeds, Table V in Paper)

Values are sample mean $\pm$ within-seed sample standard deviation across 3 repeated physical executions ($ddof=1$):

| Arm | Seed | Roll RMS (°) | Peak Roll (°) | Net Drift (°) | Action Rate $\|\Delta a\|$ |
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

*Mathematical Variance Reconciliation:* For 3 repeated trials per seed across 4 seeds ($K=4, n=3, N=12$), the pooled sample variance satisfies:
$$s_{\text{all}}^2 = \frac{\sum_{j=1}^4 (n-1) s_j^2 + \sum_{j=1}^4 n (\bar{x}_j - \bar{x})^2}{N-1} = \frac{\sum_{j=1}^4 2 s_j^2 + \sum_{j=1}^4 3(\bar{x}_j - \bar{x})^2}{11}$$
Both tables derive from the exact same raw JSONL records in `data/from_robot_raw/` over steps 61..400.

#### Primary Statistical Comparisons
1. **Action Rate Smoothing (Arm 4 vs Arm 3):** Under matched 50-ms simulation delay, the calibrated 2nd-order observer achieves a 29.3% reduction in seed-level action rate $\|\Delta a\|$ ($0.487 \pm 0.071$ vs $0.689 \pm 0.148$). In the primary paired seed-level comparison ($N=4$), this difference is not statistically significant at the 0.05 level (paired $t$-test $p = 0.083$; Welch $t$-test $p = 0.064$).
2. **Heading Drift Tradeoff:** Arm 4 exhibited 39.9% higher heading drift rate ($3.05 \pm 0.85^\circ$/s vs $2.18 \pm 0.61^\circ$/s across 12 trials; net drift $+51.8 \pm 14.4^\circ$ vs $+37.1 \pm 10.4^\circ$; paired $p = 0.222$).
3. **Attitude Invariance:** Paired comparisons did not detect statistically significant differences in Roll RMS (paired $p=0.528$) or Pitch RMS (paired $p=0.697$). Arm 1 vs Arm 3 Roll RMS paired $p = 0.854$.
4. **Variance Structure:** Within-checkpoint repeatability ($\sigma_{\text{within}} \in [6.1^\circ, 6.8^\circ]$) is substantially smaller than between-seed-mean variation ($\sigma_{\text{between}} \in [9.6^\circ, 18.4^\circ]$), demonstrating that multi-seed evaluation is necessary on this platform.
5. **Fixed Execution-Order Confound:** Because block order was fixed ($\text{Arm 1} \to \text{Arm 3} \to \text{Arm 4}$), Arm 4 systematically ran third, facing progressive pack voltage sag ($12.20 \to 12.16 \to 12.12$~V) and potential motor thermal accumulation.

---

### Archived Exploratory Single-Seed Pilot Locomotion Runs (v154, v155, v156) — Superseded

*Historical Context:* Initial exploratory single-seed (seed 101 only) pilot trials evaluated on the physical quadruped prior to the 36-trial benchmark. **Superseded by `data/from_robot_raw/`**.

| Metric | `v154`: Arm 1 (Baseline) | `v155`: Arm 4 (Treatment) | `v156`: Arm 3 (2nd-Order Obs) | `v156`: Arm 3 (1st-Order Obs) |
|---|:---:|:---:|:---:|:---:|
| **Model Checkpoint** | Arm 1 (Seed 101) | Arm 4 (Seed 101) | Arm 3 (Seed 101) | Arm 3 (Seed 101) |
| **Model SHA256** | `d0a83b3d` | `7bcc94bb` | `caaf2722` | `caaf2722` |
| **Observer Config** | `nominal_1st_order` | `calibrated_2nd_order` | `calibrated_2nd_order` | `nominal_1st_order` |
| **Observer Matched to Train?** | Yes | Yes | Mismatched | Yes |
| **Steps Completed** | 608 (30.40 s) | 608 (30.40 s) | 789 (39.45 s) [Confounded] | 797 (39.85 s) [Confounded] |
| **Falls / Recovery Triggers** | 0 | 0 | 0 | 0 |
| **Start Battery Voltage** | 12.27 V | 12.13 V | 11.94 V | 11.99 V |
| **Roll RMS (°)** | 4.63° | 4.20° | 6.07° [Corrupted] | 3.98° [Corrupted] |
| **Roll Mean ± Std (°)** | 4.26° ± 1.82° | 3.81° ± 1.77° | 5.75° ± 1.93° | 3.61° ± 1.68° |
| **Peak Roll Angle (°)** | 7.96° | 7.52° | 8.71° | 7.12° |
| **Pitch RMS (°)** | 1.92° | 1.87° | 3.79° [Corrupted] | 1.99° [Corrupted] |
| **Pitch Mean ± Std (°)** | -0.49° ± 1.85° | -0.60° ± 1.77° | -3.35° ± 1.78° | -1.24° ± 1.56° |
| **Integrated Yaw Drift (°)** | 37.49° | 107.92° | 54.13° | 86.70° |
| **Yaw Drift Rate (°/s)** | 1.23 °/s | 3.55 °/s (2.9x worse) | 1.37 °/s | 2.18 °/s |
| **Action Rate $\|\Delta a\|$** | 0.5443 | 0.6249 | 0.4101 | 0.6124 |
| **Joint Target Rate $\|\Delta q_\text{des}\|$** | 0.1242 rad/step | 0.1250 rad/step | 0.1165 rad/step | 0.1201 rad/step |
| **ORT Inference Latency** | 0.49 ms | 0.60 ms | 0.58 ms | 0.56 ms |
| **Total Control Loop Time** | 7.11 ms | 8.31 ms | 7.25 ms | 7.09 ms |

#### Key Audit Findings & Caveats:
1. **Exploratory Pilot Scope:** These results are single runs from a single training seed (s101). They cannot establish statistically reliable performance differences or demonstrate generalizable locomotion superiority.
2. **Roll vs. Yaw Drift Tradeoff:** While Arm 4 (Treatment) achieved a modest Roll RMS reduction (4.20° vs 4.63° for baseline), it exhibited 2.9× higher yaw drift rate (3.55°/s vs 1.23°/s), meaning heading stability was severely degraded.
3. **Arm 3 Runway Overrun & IMU Handling Confound:** Both Arm 3 runs (39.5 s and 39.9 s) exceeded the 5-m runway; the robot was manually picked up and repositioned during continuous IMU logging. These repositioning intervals were not excised from telemetry. Consequently, the reported pitch/roll shifts (including the 1.99° vs 3.79° pitch comparison) are confounded by human handling and cannot be cited as causal proof of observer mismatch.


### Latest reviewed run — v136 (descriptive, single trial)

`hardware_run_log/v136/pug_rl_20230302_210401.jsonl` records 1,206 policy
steps, 20-Hz target, readback disabled during policy, and zero recovery loops.
The monotonic loop-start summary and CPG phase-clock summary are in the opening
audit note and are reproducible with `DATA/analyze_hardware_log_timing.py`.
This log is not linked to a verified repository commit or exact training
checkpoint/configuration, and the raw accelerometer peak is not an impact-force
measurement. Do not interpret one run as a controlled intervention result.

### v49_first_rl_walk — Run 36, model_3500

| Metric | Value |
|---|---|
| File | telemetry_1150steps_55s.jsonl |
| Steps | 1,343 (1,150 RL + 193 recovery) |
| Duration | 55.1 s |
| Actual control rate | 24.4 Hz |
| Mean vel_est_x | +0.166 m/s (target 0.20 → 83%) |
| Recovery steps | 193 / 14.4% — bus-chatter gyro spike, NOT real falls |
| pwm_actual coverage | 85.6% |
| Policy commit | dbabc6d (rospug-cpg-rl) |

### v50_mitigation_test — Run 36, model_3500/4000

| Metric | Value |
|---|---|
| File | telemetry_994steps_47s.jsonl |
| Steps | 1,142 (994 RL + 148 recovery) |
| Duration | 47.4 s |
| Actual control rate | 24.1 Hz |
| Mean vel_est_x | +0.165 m/s |
| Recovery steps | 148 / 13.0% — same bus-chatter artifact |

### v51–v53 — Run 43 Policy (8-dim residual, archived)
Hip asymmetry persisted across scale clamping and runtime hip cap tests. Confirmed
the 8-dim residual architecture with hardcoded multipliers could not learn a symmetric
gait. Led to the architectural migration to 16-dim PMTG.

### v54 — Bus Chatter Root-Caused
9 recovery events all `gyro_mag>80` from STM32 serial IMU crosstalk. Fixed via
3-sample per-axis median filter in `_ingest_gyro()`.

### v55–v59 — PMTG Architecture Transition Runs (archived)
Iterative tests spanning gyro filter validation (v55), hip oscillation discovery (v56),
and the final confirmation that Run 43's 8-dim policy was unrecoverable (v57–v59).

### v60 — PMTG 16-dim Best Baseline ⭐

| Metric | Value |
|---|---|
| File | hardware_run_log/v60/pug_rl_20230302_210115.jsonl |
| Steps | 963 |
| Duration | 35.7 s |
| Architecture | PMTG 16-dim (Run 44.2 policy) |
| Thigh diag asym | \|LF-RB\| = 0.0034 rad (excellent) |
| Net yaw torque | +0.008 (near-zero — no circling!) |
| Root cause | RF calf stuck at 0.507 rad min (25–50% of steps) — progressive drag |

> **Best run to date.** Zero circling. Degradation traced to unpenalised calf asymmetry.

### v61 — Gait Degradation Reproduced (16-dim, Run 44.2)

| Metric | Value |
|---|---|
| File | hardware_run_log/v61/pug_rl_20230302_210836.jsonl |
| Steps | 705 |
| Duration | 23.5 s |
| Calf diag asym | LB_calf=0.558 vs RF_calf=0.604 — \|LB-RF\|=0.085 rad |
| Root cause | Same RF calf min-bound saturation as v60, worse episode |

> Led to adding `calf_diag_diff` to the `rew_action_diag_asym` penalty.

### v62 — Circling Regression (12-dim, Run 44.3)

| Metric | Value |
|---|---|
| File | hardware_run_log/v62/pug_rl_20230302_210344.jsonl |
| Steps | 898 |
| Duration | 29.9 s |
| LF hip mean | +0.134 rad (at max limit 66% of steps) |
| Net yaw torque | +0.061 (circling) |
| Calf diag asym | 0.005 rad (**calf fix confirmed working!**) |
| Root cause | LF hip logit saturated at +1.0 — baked-in attractor from bad fine-tune prior |

> Calf penalty fix confirmed working. Hip saturation from fine-tuning an asymmetric checkpoint.
> Triggered fresh training from scratch (Run 44.3, iter 0, 12-dim action space).

### v63–v67 — GPO Beta Bug & Saturation Breakthrough (12-dim, Run 44.3)

| Metric | Value |
|---|---|
| Files | `v63` to `v67` JSONL logs |
| Architecture | PMTG 12-dim (Run 44.3 policy, fresh scratch) |
| Saturation | ~50% mean, 100% boundary spikes continuously |
| Root cause | **GPO Beta Bug**: Fragile RL iteration (`t`) math in `rospug_env.py` caused Gompertz beta schedule to collapse (jump to 1.0 or pin to 0.1). Policy trained saturated. |

> **Major Breakthrough:** The continuous extreme-boundary operation left zero headroom for disturbance rejection, causing phantom gyro noise to drive catastrophic tip-overs (e.g. 5 falls in v67). The GPO beta math was fixed and `rew_scale_joint_pos_err=-0.2` was added to force bandwidth compliance.

### v68–v72 — 16-dim Architecture Debugging (post-GPO-fix)

| Run | Key Finding |
|---|---|
| v68 | First run with GPO beta fix. Policy still saturated — training artifacts from earlier runs persisted. |
| v69 | Obs normalisation mismatch detected: hardware using stale 52-dim stats vs policy's 56-dim obs. |
| v70 | Fixed obs normaliser mismatch. Still erratic — `last_cmd_ctrl` buffer poisoning suspected. |
| v71 | Confirmed observation poisoning: `_last_cmd_ctrl` was updated *after* adding `default_joint_pos`, feeding wrong action history to policy. |
| v72 | Hardcoded `default_joint_pos` leans removed (16-dim arch handles leans natively via `thigh_offset`). |

> **Key Bug Found (v71):** The observation buffer `obs[30:46]` was being populated with `ctrl + default_joint_pos` instead of pure `ctrl`. The policy "saw" fake structural offsets in its action history and panicked, generating extreme compensatory commands.

### v73–v75 — `_joint_names` Indexing & Sign Fixes

| Run | Key Finding |
|---|---|
| v73 | `_joint_names` ordering bug found: hips/thighs/calves were grouped incorrectly, corrupting internal state and telemetry mapping. |
| v74 | `thigh_offset` sign bug: offset was being multiplied by `THIGH_SIGN` (which inverted it for left legs), corrected to additive only. |
| v75 | Erratic left-side behaviour persisted — narrowed to hardware PWM mapping axis inversions. |

### v76–v80 — Hardware Axis Inversion Discovery & Resolution

| Run | Symptom | Root Cause | Fix Applied |
|---|---|---|---|
| v76 | "Legs going too backwards" | Residual `last_cmd_ctrl` observation poisoning still active | Fixed buffer update order |
| v77 | Very bad movement | `_joint_names` indexing mismatch persisted in some code paths | Fully corrected joint name ordering |
| v78 | Very bad leg position | `default_joint_pos` structural leans still causing "double-lean" | Zeroed `default_joint_pos` |
| v79 | Back-right leg going backward | **Isaac Lab URDF flaw**: policy learned to output `-ctrl` for RB thigh to lean forward (URDF joint axis inverted in sim). Hardware servo needed matching inversion. | Inverted BR_thigh PWM mapping |
| v80 | Aggressive spinning (~17 rad/s yaw) | Only 1 of 4 thigh servos was inverted — 3 legs swept forward, 1 swept backward, creating asymmetric torque. **All 4 thigh servos were inverted vs. Isaac Lab.** | Inverted all 4 thigh PWM mappings (`-(ctrl)`) |

> **Key Discovery (v79–v80):** The Isaac Lab URDF has a joint axis flaw on all four thigh joints where the axis direction is opposite to the physical hardware. The RL policy learned to compensate for this in simulation. On hardware, all 4 thigh PWM mappings must invert the control sign to match the simulation's convention.

### v81 — First Coordinated Trot (Walking Backward) ⭐

| Metric | Value |
|---|---|
| File | hardware_run_log/v81/pug_rl_20230302_210244.jsonl |
| Steps | 184 |
| Outcome | **Partial Success** — all 4 legs coordinated for the first time. Robot walked consistently without spinning or collapsing. Direction was backward (vx commanded +0.2, robot moved backward). |
| Root cause | Over-inversion: `-(ctrl)` negated both the CPG oscillation AND the `thigh_offset`. Oscillation direction reversal caused backward locomotion. |

> **Milestone:** First fully coordinated trot on hardware. The fix for v82 is to revert `_action_to_pwm` back to `+(ctrl)` and instead negate only `thigh_offset` in `_cpg_to_joints`, applying the hardware axis correction selectively to the static lean without reversing the swing/stance oscillation.

---

## §05 — Static Calf-Mapping Measurements

**Status:** Pilot static readings complete; held-out/dynamic validation remains outstanding.

**Script:** `scripts/calibration/m1_open_loop_tracking.py`

| File | Description |
|---|---|
| `FL_tracking_result.json` | 22 samples (11 linear + 11 cubic setpoints), per-arm MAE for FL calf |
| `FR_tracking_result.json` | Same for FR |
| `BL_tracking_result.json` | Same for BL |
| `BR_tracking_result.json` | Same for BR |
| `m1_tracking_summary.json` | Global MAE across all 4 legs, both arms |
| `m1_tracking_plot.png` | 4-panel error line plot (Linear, −1×Linear, Cubic) |

- Measurement method: manual protractor reading at the calf-thigh output link; approximately 1° reading precision
- Mapping checks: 11 commanded angles, −0.5 → +0.5 rad in 0.1 rad steps; per-leg coefficients came from the distinct sparse PWM/output-angle calibration sweeps
- Reported result: 0.666° global cubic MAE in one manual ascending check. The 1.63° sign-corrected linear comparator is reconstructed from mirrored readings, not a separate measured arm.

> The reported sub-degree error is below the approximate manual-reading resolution. These single-pass measurements do not establish repeatable bidirectional tracking accuracy or locomotion benefit. The separate `02_fourbar_linkage` sweep uses 7 or 8 PWM points per leg; it is not the 11-angle mapping check.

---

## §04 — Open-Loop CPG Runs

### v44_stable_trot_walk
- trot_1158steps_48s.jsonl — first stable hardware trot
- walk_1044steps_43s.jsonl — first stable hardware walk
- Left drift observed (open-loop artefact, RL corrects this)
- Both logs used for ActuatorNet training dataset

### v45_duty_factor_aligned
- trot_duty_corrected.jsonl — duty_factor 0.60–0.65 (≥2 feet grounded at all times)
- walk_duty_corrected.jsonl — duty_factor 0.70–0.75
- Verified flight phase eliminated, kinematic alignment with Isaac Lab confirmed

---

## §05 — Training Runs (Isaac Lab)

### run36_anti_spin — 2026-09-03_15-24-57
- agent_config.yaml, env_config.yaml — full PPO + env config
- model_3500_deployed.pt — symlink to deployed checkpoint
- tensorboard.tfevents — symlink to raw events
- provenance.txt — git commits for both repos
- Key: rew_scale_yaw_drift=-30.0, DR_STAGE=0, 8-dim pure Trot

### run37_model4000 — 2026-09-08_10-50-53
- DR_STAGE=2, 8-dim residual — deployed as v50-v53 baseline

### run44_pmtg_16dim — PMTG Architecture Introduction (**ARCHIVED**)
- 16-dim absolute PMTG action space (thigh_amp×4, hip_signed×4, calf_amp×4)
- Removed all legacy delta scales, hip caps, rate limiters
- DR_STAGE=1, clip=0.2, lr=3e-4, entropy=0.01

### run44.1_pmtg_symmetry_fix
- Fixed >30° pitch bug: asymmetric calf bounds (front 0.80, rear 1.65) → both 0.80 rad
- ep_len immediately → 550+ steps, DR_STAGE=2

### run44.2_pmtg_diag_asym
- Added calf dimensions to rew_action_diag_asym (RF calf stuck at 0.507 in v60/v61)
- Penalty scale: -3.5 → -5.0
- Fine-tuned from model_2600.pt: clip=0.1, lr=5e-5, entropy=0.006
- Deployed: v60 (best), v61, v62

### run44.3_fresh_scratch
- **Trigger:** v62 LF hip saturating at +1.0 for 66% of steps — unfixable via fine-tuning
- `action_space` = 12 (dead 4 dims eliminated), `observation_space` = 56
- `rew_scale_hip_indiv` = -0.5 (increased from -0.15)
- Fresh from iter 0: clip=0.2, lr=1.0e-3, entropy=0.01, `resume_start_iter=0`
- GPO beta bug fixed mid-run (fragile iteration math causing schedule collapse)
- **Current deployed policy** — used for all v68–v81 hardware runs

---

## §06 — Observation Normaliser

| File | Description |
|---|---|
| obs_stats_model4000_52dim.npz | Binary numpy (mean + var, 52 dims) — **ARCHIVED** (8-dim action era) |
| obs_stats_model4000_52dim.json | Human-readable JSON dump — **ARCHIVED** |

> ⚠️ **Current obs_stats is 56-dim** (12-dim prev_action + 8-dim CPG phases).
> Generated from `policy.pt` via `model.obs_normalizer._mean` / `._var`.
> Located in the run's `exported/obs_stats.npz`. The 52-dim files are kept for reference only.

- Dims 1 and 2 (vy, yaw_rate): var=0.0 — zero-variance from constant-zero training
- Formula: obs_norm = clip((obs - mean) / sqrt(var + 1e-8), -10, +10)

---

## §07 — TensorBoard Exports (CSV)

| File | Rows | Columns |
|---|---|---|
| run36_anti_spin_scalars.csv | 1,482 | 14 |
| run37_model4000_scalars.csv | 1,014 | 14 |

Scalar tags: Train/mean_reward, Train/mean_episode_length, Loss/entropy, Loss/surrogate,
Loss/value, Loss/learning_rate, Policy/mean_std, Perf/total_fps,
Perf/collection_time, Perf/learning_time (+ /time variants)

> ⚠️ Per-reward-term breakdown (rew/velocity, rew/yaw_drift, etc.) NOT exported.
> RSL-RL only logs aggregate reward. Need to add component logging to env.

---

## §08 — Legacy SB3 Evaluations (MuJoCo, ARCHIVED)

| File | Phase | Best Eval Reward |
|---|---|---|
| mixed_phase2_run1_evaluations.npz | Phase 2 | ~3,702 |
| mixed_phase2_run1_continued_evaluations.npz | Phase 2 resume | ~3,909 |
| mixed_phase3_fast_evaluations.npz | Phase 3 | ~3,895 |
| mixed_phase4_speed_evaluations.npz | Phase 4 | 3,889 ± 321 |
| mixed_phase5_cpg_v2_evaluations.npz | Phase 5v2 | 4,059 ± 95 (best MuJoCo) |
| mixed_phase6_hw_sync_evaluations.npz | Phase 6 | ~2,182 |
| mixed_phase7_highspeed_evaluations.npz | Phase 7 | ~1,800 |
| mixed_phase8_gentle_highspeed_evaluations.npz | Phase 8 | ~2,182 |
| lstm_phase1_foundation_evaluations.npz | LSTM Ph1 | ~1,080 |

> These are from the ARCHIVED MuJoCo/SB3 stack (9-dim action space, different architecture).
> Use for historical training curve plots ONLY — not comparable to current Isaac Lab runs.

---

## §09 — Hardware Actuator Benchmark & Observer Calibration Dataset (H2)

| Directory / File | Description | Status |
|---|---|---|
| `scripts/h1_benchmark/` | 44 physical benchmark JSONL records: 11 profiles across all 4 calf joints (FL, FR, BL, BR). | **FROZEN (Commit `4026b01`)** |
| `scripts/results/h2/calibrated_observer_params.json` | Unpinned 2nd-order parameters ($\omega_n \in [13.68, 21.05]\text{ rad/s}, \zeta \in [0.649, 0.895]$). | Verified |
| `scripts/results/h2/h2_fair_baselines_evaluation_results.json` | 4-way baseline comparison across all 4 legs on 5 strictly held-out profiles per calf. | Verified |
| `scripts/results/h2/h2_timing_and_shifts_analysis.json` | Monotonic interval telemetry ($\Delta t = 49.99 \pm 0.79\text{ ms}$) and discrete shift sensitivity. | Verified |
| `scripts/results/h2/per_leg/{FL,FR,BL,BR}/` | Per-leg calibration parameters and single-pass held-out evaluation results. | Verified |

### Dataset Characteristics
- **Profiles per leg**: 6 calibration (0.5 Hz, 1.5 Hz sinusoids, $\pm 0.10$ rad steps), 5 held-out (1.0 Hz, 3.0 Hz sinusoids, `gait_replay_v137`).
- **Timing stability**: Mean sample interval $\Delta t = 49.99 \pm 0.79\text{ ms}$ ($N=8,756$ hardware transitions, 99% within $[49.49, 50.11]\text{ ms}$).
- **Hardware safety limits**: Symmetric $[450, 550]$ PWM across all 4 legs (eliminating the legacy right-side $[450, 505]$ clipping artifact).
- **Neutral calibration**: 515 PWM for FL; 500 PWM for FR, BL, BR.
- **Provenance verification**: Explicit `execution_mode: physical_serial_readback` and `mock_enabled: false`. Mock replay divergence: 11.4--16.1 PWM RMS.
- **Key Finding**: Adding a 1-sample discrete transport delay ($50\text{ ms}$) to the nominal 40-ms filter accounts for **48.1%--61.4%** of held-out error, proving that the observed $\sim 90\text{ ms}$ effective lag is **1 discrete sample delay (50 ms) + ~39 ms physical servo response**. Continuous second-order modeling recovers 51.0%--67.1% total error.

---

## §10 — Step 0 Move Duration & Latency Sweep Dataset (Physical Quadruped)

| Directory / File | Description | Status |
|---|---|---|
| `data/step0_duration_sweep_all12/` | 480 physical step-response JSONL records across all 12 servos (calves, thighs, hips) sweeping move duration $D \in \{10, 25, 50, 100\}\text{ ms}$. | **VERIFIED (29 Oct 2026)** |
| `data/step0_duration_sweep_all12/step0_clustered_uncertainty.json` | Clustered sandwich SE and grouped bootstrap ($B=10{,}000$) uncertainty analysis. | Complete |
| `scripts/paper/analyze_step0_duration_sweep.py` | Standalone analysis tool computing $t_\text{onset}$, $t_{50\%}$, $t_{90\%}$ and linear regressions. | Executable |
| `scripts/paper/compute_step0_clustered_uncertainty.py` | Clustered uncertainty calculation script across 12 servo clusters. | Executable |

### Whole-Body Dataset Characteristics (ALL 12 SERVOS, N=480)
- **Joints tested**: All 12 bus servos (4 calves, 4 thighs, 4 hips).
- **Move durations & amplitude**: $D \in \{10, 25, 50, 100\}\text{ ms}$, bidirectional, 5 repeats ($480\text{ total runs}$). A nominal step amplitude of $\pm 0.10\text{ rad}$ was commanded as $\pm 21$ PWM ticks, which corresponds to approximately $\pm 0.088\text{ rad}$ under the 240° driver scale ($1000/4.1888 \approx 238.7$ ticks/rad).
- **Global linear regression**: $t_{50\%}(D) = 58.95\text{ ms} + 0.350 \cdot D \quad (R^2 = 0.454)$.
- **Base intercept uniformity ($t_0$)**: $59.10\text{ ms}$ (calves), $59.96\text{ ms}$ (thighs), $57.78\text{ ms}$ (hips) — uniform within $\pm 1.2\text{ ms}$.
- **Uncertainty bounds**:
  - Ordinary OLS 95% CI on slope $\alpha$: $[0.315, 0.384]$.
  - Cluster-Robust Sandwich 95% CI (df=11): $[0.323, 0.377]$.
  - Grouped Bootstrap 95% CI ($B=10{,}000$ servo clusters): $[0.328, 0.374]$ (intercept 95% CI $[56.5, 61.8]\text{ ms}$).
- **Empirical interpretation**:
  1. Regression intercept $t_0 = 58.95\text{ ms}$ represents a common fixed latency component (combining bus transaction time and initial mechanical rise to 50% position), rather than a pure UART transport delay.
  2. The slope $\alpha = 0.350$ is firmly bounded within the hybrid regime ($0.2 \le \alpha < 0.4$), refuting pure wire-delay and pure velocity-ramp assumptions.

### Methodological Justification: Why Calf Servos Were Tested (And Not Thighs/Hips)
1. **Four-Bar Linkage Kinematics & Non-Linearity**: Thighs and hips are direct-drive, whereas calves use an asymmetric four-bar linkage mechanism introducing non-linear gearing and $3^\circ\text{--}5^\circ$ mechanical backlash (Test 13). It is the most non-linear and compliance-prone joint on the robot.
2. **Contact Dynamics & Ground Clearance**: The calf directly governs foot placement, ground clearance during swing, and impact absorption at touchdown. Any unmodeled phase lag in the calf joint causes foot scuffing or premature contact, directly inducing falls.
3. **Identical Actuator Models & Shared Half-Duplex Bus**: All 12 servos on the ROSpug are identical Hiwonder digital bus servos sharing a single half-duplex 500k-baud daisy-chained UART bus. The $\sim 45\text{ ms}$ electronic communication latency measured on the calves applies identically across thighs and hips.
4. **Kinematic Safety on Suspended Rig**: Moving the calf sweeps the lower shank without altering torso orientation or risking collision with chassis hardstops during continuous dynamic frequency sweeps.

---

## §11 — Canonical 36-Trial Multi-Seed Hardware Locomotion Benchmark (`data/from_robot_raw/`)

| File Pattern | Description | Status |
|---|---|---|
| `data/from_robot_raw/pug_rl_arm1_seed_*_trial*.jsonl` | 12 physical runs: Arm 1 baseline across seeds 42, 101, 2026, 31415 (3 repeats each). | **VERIFIED (03 Nov 2026)** |
| `data/from_robot_raw/pug_rl_arm3_seed_*_trial*.jsonl` | 12 physical runs: Arm 3 (50 ms delay) across seeds 42, 101, 2026, 31415 (3 repeats each). | **VERIFIED (03 Nov 2026)** |
| `data/from_robot_raw/pug_rl_arm4_seed_*_trial*.jsonl` | 12 physical runs: Arm 4 (50 ms + 2nd-order obs) across seeds 42, 101, 2026, 31415 (3 repeats each). | **VERIFIED (03 Nov 2026)** |

### Benchmark Execution Standards
- **Standardized Duration Protocol**: 400 policy steps at 20 Hz (20.0 s total; nominal 4.0 m forward displacement on a 5.0-m rubber runway).
- **Steady-State Window**: Active evaluation window over steps 61..400 (17.0 s, 340 steps), discarding initial 3.0 s of gait ramp.
- **Zero Falls / Recoveries**: 0 falls across all 36 trials.
- **Control Loop Latency**: Steady-state loop time averaged $6.17\text{--}6.30$~ms (loop start to outbound command publication); policy-loop readback was disabled (`servo_readback_poll.enabled = False`) and IMU polled in a background thread (~200 Hz).
- **Interleaving Protocol**: Fixed block order `[Arm 1 -> Arm 3 -> Arm 4]` with 60 s motor cooldown between runs. Pack voltage started at $12.20 \pm 0.13$~V (Arm 1), $12.16 \pm 0.11$~V (Arm 3), and $12.12 \pm 0.09$~V (Arm 4).
- **Core Results**:
  - Arm 4 action rate $\|\Delta a\| = 0.487 \pm 0.071$ vs Arm 3 $0.689 \pm 0.148$ (-29.3% seed-level reduction; paired $p = 0.083$, not significant at $\alpha = 0.05$).
  - Arm 4 yaw drift rate $3.05 \pm 0.85^\circ$/s vs Arm 3 $2.18 \pm 0.61^\circ$/s (+39.9% higher heading drift).
  - Paired Roll RMS ($p=0.528$) and Pitch RMS ($p=0.697$) tests show no significant differences at $N=4$ seeds.
  - Variance ratio: between-seed variation exceeds within-checkpoint repeatability ($\sigma_{\text{between}}/\sigma_{\text{within}} = 3.0\times$ Arm 1, $1.4\times$ Arm 3, $2.1\times$ Arm 4).

---

## §12 — Archived Exploratory Single-Seed Pilot Trials (v154–v156, SUPERSEDED)

| Run ID | Arm & Description | Observer Mode | Log File | Historical Findings & Limitations |
|---|---|---|---|---|
| **v154** | **Arm 1 (Nominal Baseline)** | `nominal_1st_order` ($\tau = 40\text{ ms}$) | [`v154_arm2_seed_101_arm1/pug_rl_20230302_210129.jsonl`](../hardware_run_log/v154_arm2_seed_101_arm1/README.md) | Single-run pilot (seed 101): Roll RMS $4.63^\circ$, Pitch RMS $1.92^\circ$, yaw drift rate $1.23^\circ/\text{s}$. Superseded by 36-trial benchmark. |
| **v155** | **Arm 4 (Fully Matched Treatment)** | `calibrated_2nd_order` ($\omega_n = 22.492, \zeta = 0.889$) | [`v155_arm2_seed_101_arm4/pug_rl_20230302_210119.jsonl`](../hardware_run_log/v155_arm2_seed_101_arm4/README.md) | Single-run pilot (seed 101): Roll RMS $4.20^\circ$, yaw drift rate $3.55^\circ/\text{s}$. Superseded by 36-trial benchmark. |
| **v156** | **Arm 3 (Plant Delay Ablation)** | Evaluated under both `nominal_1st_order` and `calibrated_2nd_order` | [`v156_arm2_seed_101_arm3/`](../hardware_run_log/v156_arm2_seed_101_arm3/README.md) | Confounded pilot trial: both runs exceeded 5-m runway and required manual handling during active logging. Superseded by 36-trial benchmark. |


