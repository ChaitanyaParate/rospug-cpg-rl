# MISSING_DATA — What Has Not Been Collected Yet

> Last updated: 2026-09-09
> Priority levels: 🔴 CRITICAL (paper cannot be submitted without this)
>                  🟡 IMPORTANT (weakens claims significantly)
>                  🟢 STRETCH (nice to have)

---

## 🔴 CRITICAL — Must Collect Before Submission

### M1 — Open-Loop Trajectory Tracking Experiment
**Needed for:** Paper §3 ("0.90° MAE cubic correction")
**Gap:** The 0.90° number is a regression fit residual, NOT a tracking error.
The paper needs a before/after experiment: command a known sine/triangle
trajectory through (a) the old naive linear PWM mapping and (b) the cubic-
corrected mapping, log actual output angle via protractor or camera,
compute MAE for both. Repeat on all 4 calf legs.

**How to collect:**
1. Command a slow sine sweep (e.g. 0.5 Hz, ±40°) to one calf servo
2. Photograph or measure actual output link angle at each PWM setpoint
3. Compare to commanded angle under linear and cubic mapping
4. Repeat for FL, FR, BL, BR calves

**Files that will go here:** `05_tracking_experiment/` (not yet created)

---

### M2 — Actuator Bandwidth Under Load
**Needed for:** Paper §2 ("~5.5 Hz actuator bandwidth")
**Gap:** The 5.5 Hz figure was measured with only ONE servo moving, robot
suspended (unloaded). Under real operation, 12 servos write commands
simultaneously on the same serial bus. Bus contention may reduce effective
bandwidth. The paper states this without qualification.

**How to collect:**
1. Repeat test6_bode sweep (0.5–8 Hz sine) on a single servo
2. While simultaneously commanding the other 11 servos at 30 Hz (their
   normal operating rate during trot)
3. Measure -3 dB point and compare to the unloaded 5.5 Hz baseline
4. Also log bus voltage sag during the test

**Files that will go here:** `01_actuator_characterisation/bode_under_load/`

---

### M3 — Per-Reward-Term Training Curves
**Needed for:** Paper §4 (training diagnostics, policy behaviour claims)
**Gap:** The TensorBoard exports (§07) only have aggregate Train/mean_reward.
Individual terms (velocity tracking, yaw drift penalty, action L2, foot
clearance) are not logged by RSL-RL's default logger.

**How to collect:**
Add custom TensorBoard logging to `rospug_env.py` in ~/rospug:
```python
self.extras["log"]["rew/velocity"] = self.rew_velocity.mean()
self.extras["log"]["rew/yaw_drift"] = self.rew_yaw_drift.mean()
# etc.
```
Then re-run training (or check if current run logs are recoverable).

**Files that will go here:** `07_tensorboard_exports/run3X_reward_terms/`

---

### M4 — Robot Mass Verification
**Needed for:** Torque calculations, sim-to-real inertia matching
**Gap:** The 1.65 kg figure has never been physically verified with a scale.
The battery weight (mounted under chassis) may not be included.

**How to collect:**
1. Weigh robot body (no battery) on kitchen scale — 3 trials
2. Weigh battery separately — 3 trials
3. Weigh fully assembled robot — 3 trials
4. Note scale model and precision (±X grams)

**Files that will go here:** `01_actuator_characterisation/mass_verification.json`

---

### M5 — GPO Beta_t Values Per Run
**Needed for:** Training provenance (data collection plan §6)
**Gap:** The Generalized Policy Optimization beta_t parameter follows a
Gompertz schedule. It is not logged in the current TFEvents files.
Cannot confirm the schedule actually followed the configured curve.

**How to collect:**
Add logging to the GPO update step, or read from saved checkpoint:
```python
import torch
ckpt = torch.load('model_3500.pt', map_location='cpu', weights_only=False)
print(ckpt.keys())  # check if beta_t is stored
```

**Files that will go here:** `05_training_runs/run36_anti_spin/gpo_beta_t.json`

---

### M6 — Ablation Study: Backlash vs. Bandwidth vs. Latency
**Needed for:** Paper core thesis ("backlash is the PRIMARY degradation source")
**Gap:** This is the single largest missing experiment. The abstract claims
a hierarchy (backlash > bandwidth > latency) that currently has zero
experimental support. Without this, the thesis is an assertion, not a result.

**Ablation arms to design and run:**
1. Baseline: idealized joint (linear, no backlash, full BW, target control rate)
2. Backlash-only: add the measured 3–5° hysteresis model
3. Bandwidth-only: cap actuator bandwidth to 5.5 Hz in simulation
4. Latency-only: cap control loop to 20–25 Hz (matching real hardware)
5. Combined: all three together (should match real hardware behaviour)

**Protocol rules (must be decided BEFORE running any arm):**
- Fix the evaluation metric before looking at any results
- Use the same random seed and initial conditions for all arms
- Report N independent seeds (minimum 3, ideally 5)

**Files that will go here:** `09_ablation/` (not yet created)

---

### M7 — Citation Author Names (BibTeX)
**Needed for:** paper.tex submission
**Gap:** Two \bibitem entries are missing author names:
- plos2026lowcost: missing all author names (Wu, Zhang, Wang?)
- arxiv2607_26434: missing all author names

**How to collect:**
Visit the DOI/arXiv pages and extract the full author list:
- https://journals.plos.org/plosone/article?id=10.1371/journal.pone.0356505
- https://arxiv.org/abs/2607.26434

---

## 🟡 IMPORTANT — Significantly Strengthens Claims

### M8 — Recovery Gate Positive Confirmation
**Gap:** The v49/v50 logs show recovery_mode=True on 193/148 steps.
However, the root cause (bus-chatter gyro spike vs. real fall) was inferred
from roll/pitch bounce-back. A direct tilt test (deliberately tilt the robot
to ~40° to confirm the recovery gate fires and logs correctly) would
positively confirm the telemetry is live and correct.

**How to collect:**
Run pug_rl_hw.launch, hold robot, manually tilt it beyond recovery_gyro_thresh,
check that JSONL shows recovery_mode=True and roll_deg confirms the tilt.

---

### M9 — Battery Voltage Per Run
**Gap:** Not logged in v49/v50 JSONL headers. Battery state affects servo
torque and bandwidth — an undocumented confound.

**How to collect:**
Add battery_voltage_start and battery_voltage_end to the metadata entry
written at the start of each pug_rl_node.py run.
(Code location: the initial metadata JSON write in pug_rl_node.py)

---

### M10 — Continuous Tracking Measurement
**Gap:** The §02 four-bar curves were measured at discrete PWM points
(every 50 counts) with a protractor. A continuous trace would make the
"non-linear and direction-dependent" claim much stronger visually.

**How to collect:**
Mount a small external encoder or use video + pose estimation to track
the output link angle continuously as the servo sweeps slowly (0.1 Hz).
This gives a dense hysteresis loop plot.

---

## 🟢 STRETCH — Off the Table Until CRITICAL List is Clear

### M11 — Ambient Temperature Logging
Log room temperature at the start of each hardware session.
Minor confound but free to log.

### M12 — Isaac Lab Commit Hash Per Training Run
The git commit in provenance.txt covers the hardware node (rospug-cpg-rl).
The training env commit (~/rospug, branch isaac-lab-setup) should also be
recorded per run for full reproducibility.

**Current state:**
- rospug-cpg-rl HEAD: dbabc6d
- rospug HEAD: b8d0033 (branch: isaac-lab-setup)

---

## Summary Table

| ID | Gap | Priority | Effort |
|---|---|---|---|
| M1 | Open-loop tracking experiment (linear vs. cubic) | 🔴 CRITICAL | 2–3 hrs hardware |
| M2 | Bandwidth under 12-servo bus load | 🔴 CRITICAL | 1 hr hardware |
| M3 | Per-reward-term TensorBoard logging | 🔴 CRITICAL | 30 min code + retrain |
| M4 | Robot mass on scale | 🔴 CRITICAL | 5 min |
| M5 | GPO beta_t values logged | 🔴 CRITICAL | 30 min code |
| M6 | Full ablation study (backlash/BW/latency arms) | 🔴 CRITICAL | 1–2 weeks |
| M7 | Missing author names in bibitem | 🔴 CRITICAL | 30 min research |
| M8 | Recovery gate tilt test | 🟡 IMPORTANT | 15 min hardware |
| M9 | Battery voltage in JSONL header | 🟡 IMPORTANT | 20 min code |
| M10 | Continuous tracking via encoder/video | 🟡 IMPORTANT | 1 day engineering |
| M11 | Ambient temperature logging | 🟢 STRETCH | trivial |
| M12 | Isaac Lab repo commit hash per run | 🟢 STRETCH | 5 min |

**Start here: M4 (weigh robot, 5 min), then M7 (look up authors, 30 min),
then M1 (open-loop tracking experiment, most important missing experiment).**
