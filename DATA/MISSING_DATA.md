# Paper evidence gaps and next steps

> Updated: 2026-10-27<br>
> Purpose: keep paper claims tied to existing artifacts and identify the next
> measurements needed. Reflects completed October 27 hardware benchmark and
> H2 held-out evaluation under frozen commit `4026b01ad769001399e2e7a40a6d4dc830095c2b`.

## Current Status & Diagnostic Progress (2026-10-27)

### What has been completed and verified (H2)
1. **Hardware Actuator Benchmark Dataset (`scripts/h1_benchmark/`)**:
   - 44 physical hardware runs across all 4 calf joints (FL, FR, BL, BR), each ~10 s long at 20 Hz.
   - Symmetrized PWM safety limits `[450, 550]` across all legs (eliminating legacy right-side clipping bug).
   - Per-joint neutral calibration (515 PWM FL, 500 PWM FR/BL/BR).
   - Monotonic nanosecond timestamps confirming sample rate stability ($\Delta t = 49.99 \pm 0.79	ext{ ms}$, 99% within $[49.49, 50.11]	ext{ ms}$).
   - Provenance metadata (`execution_mode: physical_serial_readback`, `mock_enabled: false`) with 11.4--16.1 PWM RMS divergence from offline mock recurrence.
   - Frozen under Git commit `4026b01ad769001399e2e7a40a6d4dc830095c2b`.
2. **Identification & Held-Out Evaluation (`scripts/results/h2/`)**:
   - 5-fold cross-validation consistently selected 2nd-order continuous dynamics (Model C) across all 4 calves.
   - Global Differential Evolution identified unpinned interior parameters: $\omega_n \in [13.68, 21.05]	ext{ rad/s}$, $\zeta \in [0.649, 0.895]$, effective low-frequency delay $2\zeta/\omega_n \in [83.8, 94.9]	ext{ ms}$.
   - 4-way baseline comparison on 5 held-out profiles per calf:
     * Nominal 40-ms observer: $1.851^\circ$ (FL), $1.850^\circ$ (FR), $1.922^\circ$ (BL), $2.447^\circ$ (BR).
     * Tuned 1st-order unshifted ($	au \in [86.1, 107.9]	ext{ ms}$): $1.432^\circ, 1.292^\circ, 1.350^\circ, 1.710^\circ$ (22.6%--30.2% error reduction).
     * Nominal + 1-Sample Delay (50 ms): $0.961^\circ, 0.715^\circ, 0.921^\circ, 1.180^\circ$ (48.1%--61.4% error reduction).
     * Calibrated 2nd-order (Model C): $0.907^\circ, 0.719^\circ, 0.916^\circ, 0.804^\circ$ (51.0%--67.1% error reduction).
3. **Physical Root-Cause Discovery (Discrete Shift Test)**:
   - Shifting commands forward by $+1$ sample ($+50	ext{ ms}$ discrete transport delay) collapses the fitted 1st-order time constants from $\sim 86	ext{--}108	ext{ ms}$ down to $38.7	ext{ ms}$ (FL), $45.0	ext{ ms}$ (FR), $39.6	ext{ ms}$ (BL), matching nominal 40-ms factory specifications.
   - **Diagnosis**: The observed ~90-ms delay is not an unmodeled 90-ms motor pole, but **1 discrete loop period (50 ms) of serial transport latency + ~39 ms physical servo mechanical response**.
4. **Sim-to-Real Deployment Finding**:
   - Swapping a 90-ms observer at deployment shifts the observation distribution fed into the neural network (trained with a 40-ms observer). Closing the sim-to-real gap requires injecting the measured 50-ms transport delay and 2nd-order plant dynamics into the simulation training environment.

## Current recommendation

The strongest code-grounded question is whether Isaac Lab's randomized
command/plant delay (effective 16.5–40 ms) represents the real
command-to-link-motion delay. The simulator mixes the previous and current
targets and sends that same mixed target to both the actuator and its
command-history observer; this is ordinary delay randomization, not an
observer-only mismatch. The physical delay has not been measured with valid
link-side ground truth, and no test has been run to compare it with the
simulated range. Frame the work as that open measurement question, not as a
demonstrated observer mismatch. The 2.7-Hz filter calculation, 5.5-Hz coarse
servo-register sweep, and roughly 2.9-Hz thigh step estimate use different
measurement chains and do not establish a bandwidth mismatch.

## Prospective study plan — no tests run

- **P0, delay representation:** first measure command-to-output-link delay on
  hardware with a synchronized encoder/camera, then compare the resulting
  distribution with the 16.5–40-ms simulated command-delay randomization.
- **P1, observer error (secondary):** under matched commands, compare the
  command-history estimate against true simulated joint state and externally
  measured physical linkage state. Report per-joint signed error, bias, MAE,
  lag, and uncertainty; validate sensor accuracy and clock alignment.
- **P2, policy effect:** only after delay/provenance checks, compare controlled
  conditions with a frozen, verified checkpoint. Measure distance, heading,
  velocity tracking, falls, and recovery; report each trial and uncertainty.
- **Baselines:** include training-time observer-time-constant randomization and
  a recurrent or explicitly time-aware policy. Match training budgets, seeds,
  sensing, and non-treatment settings. Do not treat inference-only replacement
  as a matched condition without including its distribution shift in the design.
- **Interpretation:** a null or adverse result is informative.
  * **H1 (Cross-Domain Actuator Lag & TOST Equivalence):** COMPLETED on 2026-10-30. Matched Isaac Lab simulation replays across all 11 command profiles for all 4 calves ($N=44$ pairs) confirmed physical readback lags nominal simulation by dynamic means of FL $+54.3$~ms, FR $+55.8$~ms, BL $+57.0$~ms, and BR $+82.6$~ms. All 4 calves fail to establish equivalence within the predefined analysis margin $\delta = \pm 15.0$~ms ($p > 0.998$).
  * **H2 (Dynamic Calibration & Fair Ablation):** COMPLETED & FROZEN under commit `4026b01`. Held-out evaluation on 5 profiles per calf confirms a 50-ms sample shift accounts for 48.1%--61.4% error reduction; the fair ablation confirms 2nd-order dynamics are largely redundant on typical servos ($<0.06^\circ$ MAE gain), but provide an essential 26.8% reduction on the slower-response BR outlier ($\tau=58.9$~ms, $1.098^\circ \to 0.804^\circ$).
  * **H3 (Closed-Loop Retraining & Pilot Locomotion):** SIMULATION RETRAINING COMPLETED (16/16 runs, 4 arms $\times$ 4 seeds). PILOT HARDWARE RUNS (`v154`, `v155`, `v156`, seed 101) COMPLETED AS EXPLORATORY OBSERVATIONS: Arm 4 (Treatment) achieved modest Roll RMS improvement ($4.20^\circ$ vs $4.63^\circ$), but exhibited 2.9× worse yaw drift rate ($3.55^\circ/\text{s}$ vs $1.23^\circ/\text{s}$). Arm 3 trials ran 39.5 s on a 5-m track and required manual repositioning while IMU logging continued, confounding all attitude metrics. Multi-seed, multi-run replication remains required.
  * **Step 0 (Whole-Body Move Duration Sweep):** COMPLETED across all 12 servos ($N=480$ trials). $t_{50\%}(D) = 58.95\,\text{ms} + 0.350 \cdot D$ ($R^2 = 0.454$). Intercept $t_0 = 58.95 \pm 1.2$~ms is uniform across joint groups. Clustered bootstrap 95% CI $[0.328, 0.374]$ firmly bounds the slope in the hybrid delay regime.

## Critical observer/plant comparison — P0

The policy uses a command-history joint-state observer in simulation and
deployment. The code-derived delay range should not be described as an
observer-only discrepancy: in simulation the interpolated target drives both
the actuator and the observer. The decisive unmeasured quantity is the
physical command-to-link-motion delay under the deployment command path.

- In simulation, `rospug_env.py` uses `tau=0.04 s`, `dt=0.05 s`, and a
  previous-command ratio `r ~ U(0.33, 0.80)`. The target sent to the plant is
  `(1-r)*current + r*previous`, equivalent to 16.5–40 ms of command delay at
  20 Hz. The observer filters that same mixed target. Treat this as ordinary
  command-delay randomization affecting the simulated plant and observation
  input together—not an observer-only mismatch. Deployment filters the current
  command; this code difference alone does not show that the simulated delay
  fails to represent the hardware.
- The robot uses `ActuatorNetMLPCfg` to predict actuator torque; this actuator
  entry does not specify explicit PD stiffness/damping gains. The checked
  config records effort limit 2.94, velocity limit 10.47 rad/s, armature 0.01,
  and friction 0.05. Archive/validate the exact network weights, training data,
  and config before attributing simulated response to a known bandwidth.
- Deployment uses the same nominal 40-ms observer time constant, but the
  physical comparison requires synchronized external joint/linkage sensing.
  Servo-register readback is motor-side, not link-side ground truth.
- The observer's continuous-equivalent time constant is 61.6 ms and modeled
  10–90% rise is about 135 ms. Servo-register step rise times are 79.4 ms
  (hip), 119.8 ms (thigh), and 80.2 ms (calf). A crude `0.35 / rise_time`
  estimate gives about 4.4, 2.9, and 4.4 Hz; the thigh is close to the modeled
  2.7 Hz. This conflicts with treating the separate coarse-grid median crossing
  of 5.5 Hz as a decisive 2× difference. The rule is approximate, and the
  roughly 20-ms blocking-read RTT, missing raw timestamps, coarse sweep grid,
  and possible rate limitation leave the response unresolved.
- At 20.1-ms mean host RTT, 12 serialized reads sum to about 241 ms, beyond a
  50-ms loop. The checked ROS service/SDK issues individual servo transactions
  and does not use a bulk-position read. However, Hiwonder's
  [Bus Servo Controller protocol](https://docs.hiwonder.com/projects/Bus-Servo-Controller/en/latest/docs/2.Bus_Servo_Controller_Secondary_Development.html)
  documents `CMD_MULT_SERVO_POS_READ` (command 21 / `0x15`) for reading multiple
  servo positions in one controller request. Whether this command is compatible
  with the ROSPug controller board/firmware, and its measured latency and
  reliability, are unknown. Do not call full-state polling protocol-level
  infeasible until this is tested. The current round-robin implementation reads
  one servo per step, refreshing each about every 0.6 s at 20 Hz.

### P0 — Measure real command-to-link delay against the simulated range

No valid hardware command-to-motion delay measurement exists. Do not use the
approximately 97-ms servo-register phase estimate as the real plant delay: its
blocking read, coarse sampling, missing raw timestamps, interpolation of
irregular samples, and motor-side rather than output-link sensing make that
interpretation unsafe. The 20.1-ms RTT is also only a host request/reply
measurement.

- **Simulation value:** current code applies a previous-command mixture
  `r ~ U(0.33, 0.80)` at a 50-ms step, giving an effective delay range of
  16.5–40 ms. Verify the exact active training revision/config and retain the
  raw sampled ratios or per-environment delays for each test.
- **Hardware measurement:** synchronize policy command timestamps with an
  encoder or calibrated high-speed camera tracking the output link (not only
  the servo register). Define delay from command publication to a preregistered
  physical response threshold; validate clock alignment and sensor resolution.
  Repeat over multiple commands, amplitudes, representative loads, and battery
  voltages; report trial-level distribution and uncertainty.
- **Compare:** apply matched command profiles in sim and on hardware, then
  assess whether the physical delay distribution is covered by 16.5–40 ms.
  Only after this test should the paper claim that the simulator's delay range
  is representative or mismatched. A follow-up policy experiment can then test
  whether matching the range changes locomotion.
- **RTT and voltage controls:** the existing RTT dataset has 300 transactions
  at 10.974 V (mean 20.10 ms, p95 23.18 ms, max 40.44 ms). The unloaded servo
  frequency sweep was recorded at 12.061 V. Lower supply voltage can slow servo
  motion, so these are not voltage-matched measurements. In
  `bus_servo_read_and_unpack` (SDK lines 467–479), no fixed sleep was found; it
  blocks on a reply queue with a 100-ms timeout. Thus the 20.1-ms RTT includes
  software/controller/serial path effects and is not wire-only time. Isolate
  bare transaction timing separately if needed.
- **Bulk-read check:** the documented multi-servo read remains untested on the
  actual controller/firmware; benchmark compatibility, latency, and reliability
  before claiming that full-state readback is infeasible.

The next observer experiment must compare the fixed/calibrated observer with
both (1) observer-time-constant randomization during training and (2) a
recurrent or explicitly time-aware policy. These are proposed baselines, not
completed experiments. Match training budget, seeds, checkpoint provenance,
command profiles, external sensing, and repeated hardware trials.

The full [Weddington et al. paper](https://arxiv.org/pdf/2607.26434) has been
checked. It reports a measured 76-ms Mini Pupper 2 transport delay; compares
MLP/LSTM/GRU/Transformer policies; uses synthetic PD observations for an MLP
and a learned per-joint servo MLP for an LSTM; and compares noisy with zeroed
joint-state channels. Do not claim synthetic observations, servo models, or
temporal policies as novel. This prior work makes the remaining candidate
question narrower: whether the 16.5–40-ms simulated command-delay randomization
matches physical command-to-link delay on this bus-servo platform. That gap is
not established until the synchronized hardware measurement and comparison are
completed; no such test has been run.

## Evidence already available — with limits

| Artifact | Supported statement | Not established |
|---|---|---|
| `scripts/h1_benchmark/` & `scripts/results/h2/` | 44 verified physical benchmark runs across 4 calf joints under frozen commit `4026b01`. Symmetric PWM bounds `[450, 550]`, neutral calibration, monotonic $\Delta t = 49.99 \pm 0.79	ext{ ms}$, verified physical readback. 4-way baseline comparison shows 1-sample discrete transport delay ($50	ext{ ms}$) accounts for 48.1%--61.4% error reduction, and 2nd-order dynamics accounts for 51.0%--67.1% reduction. | Output-link motion capture / optical ground truth not yet measured; stance-loaded ground reaction forces not included; closed-loop walking transfer requires simulation retraining with matched 50-ms delay. |
| `hardware_run_log/v136/pug_rl_20230302_210401.jsonl` | One 1,206-step deployment; metadata reports 60.899 s duration and zero recovery loops. From its 1,205 monotonic loop-start intervals: mean 50.004 ms, median 49.999 ms, nearest-rank p95 52.947 ms, range 29.519–73.422 ms; none exceed 100 ms. | A replicated timing distribution, causal impact of timing on gait, safe touchdown, or success/fall rate. `wall_duration_s` includes the final loop work and `rospy.Rate.sleep()` (~627 ms); first-to-last loop-start span (~60.254 s) is a different duration definition, not a lost interval. The run is not a matched comparison with the older 49.72-s timing run. |
| v136 run metadata and deployment source | Fixed configured phase increment (`dt=0.05 s`), `ctrl_hz=20`, policy-loop readback disabled, and `cpg_omega_scale=0.8` with a configured 1.0-s base period are recorded. The source computes 0.8 Hz CPG phase frequency (1.25 s phase cycle) and advances it by fixed configured dt per active policy step. Across 1,185 active phase-update intervals, mean wall interval is 50.004 ms (median 49.999 ms, nearest-rank p95 53.729 ms, range 30.664–73.436 ms); nominal phase elapsed is 59.250 s versus 59.255 s wall time, about 4.9 ms slow over this one run. Per-step velocity source is logged: 1,186 records say `neural_ve`; 20 records are prepositioning. | Whether this CPG configuration matches the exact trained checkpoint/configuration; physical link/gait frequency; causal effect of timing jitter or readback on gait. The metadata timestamp and artifact paths reflect the older device filesystem, so bind the run to source commits and training artifacts. |
| `DATA/01_actuator_characterisation/Actuator_bandwidth.json` and `hw_characterisation_all_tests.json` | Unloaded/suspended servo-register characterization: coarse-grid median crossing 5.5 Hz and 10–90% step rise times 79.4/119.8/80.2 ms (hip/thigh/calf), plus separate host RTT test. | The coarse-grid crossing and step response are not reconciled; the crude thigh estimate is about 2.9 Hz, close to the modeled 2.7-Hz observer. No synchronized link-side response or raw timestamp set establishes loaded bandwidth or command-to-link delay. |
| `DATA/02_fourbar_linkage/` | Sparse leg-specific PWM/output-angle samples include ascending/descending branches. The four-bar sweep has a different sampling grid per leg (7 or 8 PWM values), not 11 uniformly spaced points. | Dense hysteresis, repeatability, loaded/dynamic output tracking, or confidence intervals. |
| `DATA/05_tracking_experiment/` | Four-leg static angle-to-PWM checks use 11 commanded angles per mapping arm. These are distinct physical readings from the sparse PWM/output-angle sweeps used to fit the per-leg cubic maps. The cubic arm reports 0.666° MAE; the 1.63° sign-corrected linear comparison is reconstructed from mirrored readings, not a separate hardware arm. | One ascending manual sweep per leg/mapping; ~1° reading resolution; no repeated/randomized/reverse-direction/load/dynamic validation. The sub-degree MAE is below instrument resolution and does not establish precision or locomotion benefit. Do not present it as a repeated or bidirectional tracking result. |
| Archived training and hardware logs | They document policy/configuration evolution and useful failure hypotheses. | Controlled evidence that a specific reward, GPO parameterization, symmetry term, calibration, or update rate caused better hardware locomotion. Run labels alone are not reproducible provenance. |

## Next steps, in priority order (Remaining Hardware Replication Needs)

### P0 — Multi-Seed, Multi-Run Factorial Hardware Locomotion Replication

1. **Conduct Rigorous Hardware Factorial Replication:**
   - Execute multi-seed ($\ge 3$ training seeds) and multi-run ($\ge 3$ repeated runs per condition) factorial trials comparing:
     * Arm 1: Nominal plant delay + nominal 1st-order observer (Control baseline)
     * Arm 2: Nominal plant delay + calibrated 2nd-order observer (Observer ablation)
     * Arm 3: Calibrated 50-ms delay + nominal 1st-order observer (Plant delay ablation)
     * Arm 4: Calibrated 50-ms delay + calibrated 2nd-order observer (Matched treatment)
   - Use fixed run durations (e.g. exactly 25.0 s or 500 steps) within the 5-m runway bounds to avoid manual repositioning during active logging.
   - Characterize run-to-run variability and determine whether Arm 4's 2.9× yaw drift is seed-specific or systematic.

### P1 — Ground-Truth Forward Velocity and Output-Link Motion Tracking

2. **Measure Optical Ground Truth Forward Velocity:**
   - The original experimental protocol prespecified forward velocity tracking ($|v_x - v_x^\text{cmd}|$) with a 15% falsification threshold. Deploy optical tracking or runway laser timing gates to recover this primary outcome.

3. **Collect High-Speed Video / Optical Motion Capture of Lower Leg:**
   - Benchmark physical lower-leg link motion using synchronized optical tracking to isolate internal potentiometer readback from four-bar linkage compliance and backlash.

### P1 — Output-Link Optical Tracking Validation

4. **Collect High-Speed Video / Optical Ground Truth:**
   - Benchmark physical lower-leg link motion using synchronized optical camera tracking to separate motor-potentiometer readback from four-bar linkage compliance and backlash.
2. Create a claim-to-artifact ledger for every number in the abstract, tables,
   and body: source file, record/experiment ID, measurement definition, sample
   count, unit, analysis script, uncertainty, and qualification. Remove or mark
   as TODO any claim without that chain.
3. **Extend the reproducible v136 timing analysis** from the raw monotonic
   timestamps. Interval and phase-update quantiles and aggregate phase drift
   are checked; still produce the histogram and per-window phase error. Run:

   ```bash
   python3 DATA/analyze_hardware_log_timing.py hardware_run_log/v136/pug_rl_20230302_210401.jsonl
   ```
   Duration fields use different boundaries:
   `wall_duration_s` runs through final loop work and the final `Rate.sleep()`;
   first-to-last loop-start span omits that tail. Keep the old 49.72-s run
   labeled historical; its polling and timing behavior differ from v136.
4. Compare the verified 0.8-Hz configured CPG phase frequency (1.25-s phase
   cycle) against the exact checkpoint's training configuration. In v136 the
   fixed-step phase clock tracks wall time closely on average, but individual
   intervals vary; repeat the analysis across runs. Do not call this the
   mechanical gait frequency: output-link motion still needs synchronized
   measurement.
5. Reconcile methods and counts in the manuscript. In particular, distinguish
   the 11 angular targets in the M1 mapping check from the 7–8 PWM samples in
   the separate linkage sweep. Verify equations, oscillator-to-leg/joint
   mapping, sweep units/resolution, and every table value against source data.

### P1 — Measurements needed for a defensible characterization paper

6. **Collect synchronized physical ground truth for H1.** Use an encoder or
   calibrated synchronized video to measure linkage motion under matched
   commands. Validate sensor accuracy and clock alignment. Include the dynamic
   profiles needed to estimate per-joint observer error and lag; servo readback
   may remain disabled in the policy loop. State frequency grid, amplitude,
   sample rate, voltage, load, timestamp method, repeats, and uncertainty.
7. **Strengthen linkage calibration validation.** The existing 11-angle M1
   check is distinct from the sparse sweeps used to fit the mapping, but it is
   one ascending manual pass. Prespecify additional held-out angles, randomize
   command order, repeat ascending and descending sweeps on all four legs, and
   record instrument resolution. Use an output-link encoder or calibrated video
   if possible. Report direction-specific error and uncertainty; do not infer
   locomotion benefit from a static mapping check.
8. **Quantify gait outcome and impact.** Record synchronized overhead pose/video
   and preferably foot force/contact data. Report forward speed, lateral drift,
   heading drift, touchdown/stance timing, fall/intervention criteria, and
   impact metrics across repeated trials. A maximum raw accelerometer sample
   (23.4 m/s² in v136) is not a calibrated impact measurement.
9. **Repeat deployment trials with frozen artifacts.** Capture at least five
   hardware trials per condition as a pilot, randomized/interleaved where
   feasible. If retraining between conditions, use multiple independent seeds
   and report all seeds and hardware runs separately. Record battery, payload,
   surface, temperature, operator, recovery setting, command profile, and
   safety interventions.
10. **Validate observation proxies in both domains.** In simulation compare the
    command-driven joint-state proxy with true joint positions; on hardware
    compare the same proxy with synchronized external link/joint sensing. Also
    compare the neural velocity estimate with external motion tracking. Log
    source fractions, bias, MAE, lag, and failure cases. Do not substitute servo
    register readback for link-side ground truth.

### P2 — Keep only if the paper retains these methods/claims

11. **ActuatorNet:** establish what the training targets represent and how they
    were measured/derived; provide units, train/validation split by complete
    trajectories or runs (not randomly adjacent samples), held-out loaded
    validation, model/checkpoint hashes, and ablation evidence. If torque labels
    or validation provenance cannot be recovered, remove the torque-model
    performance claim and treat the model as implementation detail or omit it.
12. **Training recipe/GPO/PMTG:** attach the exact config, source commit, seed,
    checkpoint hash, normalization state, and evaluation artifacts. Explain the
    mapping from oscillator states/actions to the four leg phases and 12 joint
    targets. Any claim that GPO improves learning or transfer needs a matched
    baseline, not only a successful run.
13. **Saturation and safety limits:** compute action-bound occupancy and
    deployment-clamp occupancy from the exact evaluated policy. Do not describe
    bounded actions as a learned benefit when hardware clamps are doing the
    limiting. Validate touchdown safety independently.

## Per-run provenance required from now on

Store one immutable manifest alongside each run containing UTC start/end,
deployment and training repository commits plus dirty-state patch hashes,
checkpoint and exported-model hashes, observation-normalizer/config hashes,
calibration coefficients and servo limits, hardware/revision, battery start/end,
surface/payload/temperature, operator/trial ID, camera/force-sensor file IDs,
command profile, phase-clock settings, timing definition, velocity-source
counts, readback mode/age, dropped/rejected packets, and recovery/safety events.
Archive raw log, video/sensor data, analysis script, and derived result table.

## Do not claim from current data alone

- A causal sim-to-real improvement from cubic calibration, 20-Hz training, GPO,
  PMTG, reward shaping, or a phase-clock change.
- That backlash is the primary degradation source or that a five-condition
  ablation has been completed.
- Loaded actuator bandwidth, link-side command-to-motion delay, or safe impact
  from unloaded servo readback and a single raw accelerometer peak.
- A replicated fall/safety rate from runs with recovery disabled or from one
  successful-looking trial.
- Precision below the manual measurement resolution or bidirectional accuracy
  from one ascending static check.
