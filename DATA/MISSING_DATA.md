# Paper evidence gaps and next steps

> Updated: 2026-10-19<br>
> Purpose: keep paper claims tied to existing artifacts and identify the next
> measurements needed. This replaces the older checklist that treated a
> backlash-vs-bandwidth-vs-latency hierarchy as the paper's established thesis.

## Current recommendation

Frame the near-term paper as a **hardware-grounded characterization of timing
and actuation mismatches**, not as evidence that a particular training recipe
improves sim-to-real transfer. The present records support descriptive
component/run observations, but not a causal ranking of failure mechanisms or
an intervention benefit. Keep the training recipe, reward redesign, ActuatorNet,
and individual debugging episodes out of the central contribution unless their
provenance and controlled evidence are supplied.

## Evidence already available — with limits

| Artifact | Supported statement | Not established |
|---|---|---|
| `hardware_run_log/v136/pug_rl_20230302_210401.jsonl` | One 1,206-step deployment; metadata reports 60.899 s duration and zero recovery loops. From its 1,205 monotonic loop-start intervals: mean 50.004 ms, median 49.999 ms, nearest-rank p95 52.947 ms, range 29.519–73.422 ms; none exceed 100 ms. | A replicated timing distribution, causal impact of timing on gait, safe touchdown, or success/fall rate. `wall_duration_s` includes the final loop work and `rospy.Rate.sleep()` (~627 ms); first-to-last loop-start span (~60.254 s) is a different duration definition, not a lost interval. The run is not a matched comparison with the older 49.72-s timing run. |
| v136 run metadata and deployment source | Fixed configured phase increment (`dt=0.05 s`), `ctrl_hz=20`, policy-loop readback disabled, and `cpg_omega_scale=0.8` with a configured 1.0-s base period are recorded. The source computes 0.8 Hz CPG phase frequency (1.25 s phase cycle) and advances it by fixed configured dt per active policy step. Across 1,185 active phase-update intervals, mean wall interval is 50.004 ms (median 49.999 ms, nearest-rank p95 53.729 ms, range 30.664–73.436 ms); nominal phase elapsed is 59.250 s versus 59.255 s wall time, about 4.9 ms slow over this one run. Per-step velocity source is logged: 1,186 records say `neural_ve`; 20 records are prepositioning. | Whether this CPG configuration matches the exact trained checkpoint/configuration; physical link/gait frequency; causal effect of timing jitter or readback on gait. The metadata timestamp and artifact paths reflect the older device filesystem, so bind the run to source commits and training artifacts. |
| `DATA/01_actuator_characterisation/Actuator_bandwidth.json` and `hw_characterisation_all_tests.json` | Unloaded/suspended servo-response characterization, including coarse-grid gain/phase and step-response summaries, plus a separate bus RTT test. | Loaded link-side response, command-to-motion delay, measurement uncertainty/repeatability, or gait-condition bandwidth. Servo-reported position is not output-link ground truth. |
| `DATA/02_fourbar_linkage/` | Sparse leg-specific PWM/output-angle samples include ascending/descending branches. The four-bar sweep has a different sampling grid per leg (7 or 8 PWM values), not 11 uniformly spaced points. | Dense hysteresis, repeatability, loaded/dynamic output tracking, or confidence intervals. |
| `DATA/05_tracking_experiment/` | Four-leg static angle-to-PWM checks use 11 commanded angles per mapping arm. These are distinct physical readings from the sparse PWM/output-angle sweeps used to fit the per-leg cubic maps. The cubic arm reports 0.666° MAE; the 1.63° sign-corrected linear comparison is reconstructed from mirrored readings, not a separate hardware arm. | One ascending manual sweep per leg/mapping; ~1° reading resolution; no repeated/randomized/reverse-direction/load/dynamic validation. The sub-degree MAE is below instrument resolution and does not establish precision or locomotion benefit. Do not present it as a repeated or bidirectional tracking result. |
| Archived training and hardware logs | They document policy/configuration evolution and useful failure hypotheses. | Controlled evidence that a specific reward, GPO parameterization, symmetry term, calibration, or update rate caused better hardware locomotion. Run labels alone are not reproducible provenance. |

## Next steps, in priority order

### P0 — Resolve the paper's scope and audit every claim

1. **Select one primary question.** Recommended: characterize the timing and
   actuation behavior actually measured on the hardware. If the paper instead
   claims that a training recipe improves transfer, plan a controlled hardware
   study with matched baselines, repeated trials, and independent training
   seeds. Do not blend the two into an unrun “five-arm ablation.”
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

6. **Measure output-link dynamics and delay directly.** Use an encoder or
   calibrated high-speed video with synchronized command timestamps to measure
   command-to-link response, gain, phase, and step response under unloaded,
   stance-load, and gait-like conditions. Repeat at least three runs per
   condition; document stimulus amplitude, frequency grid, sample rate, sensor,
   timestamp source, and uncertainty. Servo readback may remain disabled in the
   policy loop; use a separate characterization setup.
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
10. **Validate observation proxies.** Compare the neural velocity estimate and
    command-driven joint-state proxy against external pose and link-side
    measurements. Log source fractions, bias, MAE, lag, and failure cases.
    Distinguish command-derived state from measurement of actual joint motion.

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
