# Paper evidence gaps and next steps

> Updated: 2026-10-21<br>
> Purpose: keep paper claims tied to existing artifacts and identify the next
> measurements needed. This replaces the older checklist that treated a
> backlash-vs-bandwidth-vs-latency hierarchy as the paper's established thesis.

## Current recommendation

Frame the paper around one planned study: whether a command-derived joint-state
observer has different error against true state in simulation and hardware,
whether calibration reduces physical error on held-out commands, and whether
observer consistency changes locomotion. None of these outcomes is established
by current records. Do not compare the 2.7-Hz filter calculation directly with
the unlike 5.5-Hz and 2.9-Hz servo-register estimates. Keep timing anomalies,
sparse static calibration, and unrelated policy debugging outside the central
scientific argument.

## H1–H3 study plan — prospective, not a result

- **H1, cross-domain error:** run matched command profiles in simulation and
  hardware. Compare the observer with true simulated joint state and
  synchronized external physical linkage state. Report per-joint signed error,
  bias, MAE, temporal lag, and uncertainty; validate sensor accuracy and clock
  alignment.
- **H2, held-out calibration:** identify observer dynamics using calibration
  profiles only. Evaluate on held-out profiles over multiple frequencies and
  amplitudes, known supply voltages, and representative loads where feasible.
- **H3, locomotion effect:** compare controlled training/deployment observer
  conditions after verifying checkpoint, normalizer, training configuration,
  and policy source. Measure forward distance, heading error, velocity
  tracking, falls, and recovery. Report every trial and uncertainty; trials,
  not within-trial samples, are the replication unit.
- **Baselines:** include training-time observer-time-constant randomization and
  a recurrent or explicitly time-aware policy. Match training budgets, seeds,
  sensing, and non-treatment settings. Do not treat inference-only replacement
  as a matched condition without including its distribution shift in the design.
- **Interpretation:** a null or adverse result is informative. H1–H3 have not
  been run; no observer correction or locomotion improvement is established.
  Verified checkpoint provenance and synchronized physical ground truth are
  prerequisites for interpreting policy effects.

## Critical observer/plant comparison — P0

The command-history joint-state observer is implemented in both Isaac Lab and
hardware deployment. The sim-to-real question is not simply whether the
2.7-Hz observer is slower than the 5.5-Hz servo estimate. It is whether
observer error against true simulated joint state differs from observer error
against measured physical joint/linkage state under matched commands. Current
data do not make this paired comparison.

- In simulation, `rospug_env.py` uses `tau=0.04 s` and a command-history
  first-order filter, while true simulated joint state is available. It filters
  the delayed target; the target is separately delayed using a randomized
  25–50 ms range at a 20-Hz control rate. Deployment uses the same nominal
  recurrence/time constant but filters the current command after publication,
  so the filter input timing path is not identical across the two code paths.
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

The next observer experiment must compare the fixed/calibrated observer with
both (1) observer-time-constant randomization during training and (2) a
recurrent or explicitly time-aware policy. These are proposed baselines, not
completed experiments. Match training budget, seeds, checkpoint provenance,
command profiles, external sensing, and repeated hardware trials.

The full text of [Weddington et al.](https://arxiv.org/html/2607.26434) has
been checked. It reports a measured 76-ms Mini Pupper 2 transport delay,
compares MLP/LSTM/GRU/Transformer policies, deploys an MLP with synthetic PD
observations and an LSTM with a learned per-joint servo MLP, and ablates noisy
versus zeroed joint-state channels. Synthetic joint observations and temporal
policies are therefore already covered by the closest prior work. Do not claim
them as novelty. The candidate gap to test is narrower: pair the same observer's
error against true simulated joint state with its error against externally
measured physical four-bar output, then test whether that error changes gait.
This distinction remains provisional until a broader related-work check and the
paired experiment are complete.

## Evidence already available — with limits

| Artifact | Supported statement | Not established |
|---|---|---|
| `hardware_run_log/v136/pug_rl_20230302_210401.jsonl` | One 1,206-step deployment; metadata reports 60.899 s duration and zero recovery loops. From its 1,205 monotonic loop-start intervals: mean 50.004 ms, median 49.999 ms, nearest-rank p95 52.947 ms, range 29.519–73.422 ms; none exceed 100 ms. | A replicated timing distribution, causal impact of timing on gait, safe touchdown, or success/fall rate. `wall_duration_s` includes the final loop work and `rospy.Rate.sleep()` (~627 ms); first-to-last loop-start span (~60.254 s) is a different duration definition, not a lost interval. The run is not a matched comparison with the older 49.72-s timing run. |
| v136 run metadata and deployment source | Fixed configured phase increment (`dt=0.05 s`), `ctrl_hz=20`, policy-loop readback disabled, and `cpg_omega_scale=0.8` with a configured 1.0-s base period are recorded. The source computes 0.8 Hz CPG phase frequency (1.25 s phase cycle) and advances it by fixed configured dt per active policy step. Across 1,185 active phase-update intervals, mean wall interval is 50.004 ms (median 49.999 ms, nearest-rank p95 53.729 ms, range 30.664–73.436 ms); nominal phase elapsed is 59.250 s versus 59.255 s wall time, about 4.9 ms slow over this one run. Per-step velocity source is logged: 1,186 records say `neural_ve`; 20 records are prepositioning. | Whether this CPG configuration matches the exact trained checkpoint/configuration; physical link/gait frequency; causal effect of timing jitter or readback on gait. The metadata timestamp and artifact paths reflect the older device filesystem, so bind the run to source commits and training artifacts. |
| `DATA/01_actuator_characterisation/Actuator_bandwidth.json` and `hw_characterisation_all_tests.json` | Unloaded/suspended servo-register characterization: coarse-grid median crossing 5.5 Hz and 10–90% step rise times 79.4/119.8/80.2 ms (hip/thigh/calf), plus separate host RTT test. | The coarse-grid crossing and step response are not reconciled; the crude thigh estimate is about 2.9 Hz, close to the modeled 2.7-Hz observer. No synchronized link-side response or raw timestamp set establishes loaded bandwidth or command-to-link delay. |
| `DATA/02_fourbar_linkage/` | Sparse leg-specific PWM/output-angle samples include ascending/descending branches. The four-bar sweep has a different sampling grid per leg (7 or 8 PWM values), not 11 uniformly spaced points. | Dense hysteresis, repeatability, loaded/dynamic output tracking, or confidence intervals. |
| `DATA/05_tracking_experiment/` | Four-leg static angle-to-PWM checks use 11 commanded angles per mapping arm. These are distinct physical readings from the sparse PWM/output-angle sweeps used to fit the per-leg cubic maps. The cubic arm reports 0.666° MAE; the 1.63° sign-corrected linear comparison is reconstructed from mirrored readings, not a separate hardware arm. | One ascending manual sweep per leg/mapping; ~1° reading resolution; no repeated/randomized/reverse-direction/load/dynamic validation. The sub-degree MAE is below instrument resolution and does not establish precision or locomotion benefit. Do not present it as a repeated or bidirectional tracking result. |
| Archived training and hardware logs | They document policy/configuration evolution and useful failure hypotheses. | Controlled evidence that a specific reward, GPO parameterization, symmetry term, calibration, or update rate caused better hardware locomotion. Run labels alone are not reproducible provenance. |

## Next steps, in priority order

### P0 — Resolve the paper's scope and audit every claim

1. **Complete H1 first.** Compare observer error against true simulated joint
   state with error against synchronized physical linkage state under matched
   commands. The current cutoff comparison is insufficient. Do not claim an
   intervention benefit before H1–H3 are run.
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
