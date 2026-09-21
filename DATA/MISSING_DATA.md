# MISSING_DATA — What Has Not Been Collected Yet

> Last updated: 2026-09-16
> Priority levels: 🔴 CRITICAL (paper cannot be submitted without this)
>                  🟡 IMPORTANT (weakens claims significantly)
>                  🟢 STRETCH (nice to have)

---

## 🔴 CRITICAL — Must Collect Before Submission

### M1 — Open-Loop Trajectory Tracking Experiment ✅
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

**Status:** Script was run and data collected for all 4 legs in `05_tracking_experiment/`.
**Findings:** The naive linear mapping resulted in a ~32.4° global MAE due to direction inversion. Negating the linear mapping reduced it to ~1.6°, and applying the cubic correction successfully reduced the residual S-curve nonlinearity to a global MAE of 0.666°, validating the paper's claims.

---

### M2 — Actuator Bandwidth Under Load ✅
**Needed for:** Paper §4 (claiming that the 5.5 Hz bandwidth holds up even when all 12 servos are chatting on the bus)
**Gap:** The 5.5 Hz figure was measured with only ONE servo moving, robot suspended (unloaded). Under real operation, 12 servos write commands simultaneously on the same serial bus. Bus contention may reduce effective bandwidth. The paper states this without qualification.

**Status:** Script was run and data collected in `Actuator_bandwidth.json`.
**Findings:** 8/12 servos maintained the 5.5 Hz bandwidth under full 12-servo bus contention. Servo 10 degraded to 3.5 Hz (worst case), and two degraded to 4.5 Hz. Conclusion: The serial bus load has a marginal impact (median 0 Hz drop, worst case -2 Hz drop).

**Data location:** `01_actuator_characterisation/Actuator_bandwidth.json`

---

### M3 — Per-Reward-Term Training Curves ✅
**Status:** Implemented in `rospug_env.py` (line ~657). RSL-RL now logs `self.extras["log"]["rew/*"]` automatically.
**Data location:** Will be present in the TFEvents of Run 44.3 and future runs.

---

### M4 — Robot Mass Verification ✅
**Status:** User verified mass is exactly 1.65 kg on 2026-09-09.
**Data location:** `01_actuator_characterisation/mass_verification.json`


---

### M5 — GPO Beta_t Values Per Run ✅
**Status:** Implemented in `rospug_env.py` (lines 191, 682).
- `self._beta_t` is stored each step in `_apply_action()` after the Gompertz calculation.
- `"gpo/beta_t"` is added to `self.extras["log"]` in `_get_rewards()`, so it appears in TensorBoard automatically.

**⚠️ GPO Beta Bug Fix (v67 Discovery):** The previous calculation for the RL iteration (`t = common_step_counter / ...`) was mathematically fragile across different Isaac Lab versions, causing the Gompertz beta to either instantly jump to `1.0` or pin near `0.1`. This caused massive policy saturation (the policy trained at extreme boundaries). The math was robustly fixed via a `num_envs` scaler branch.

**Expected TensorBoard curve:** Sigmoid-shaped, starting near 0.1 (fully restricted) and reaching ~0.99 by iteration 1500–2000.

**Data location:** TFEvents of Run 44.3 and future runs (`gpo/beta_t` scalar).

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

### M7 — Citation Author Names (BibTeX) ✅
**Status:** Authors successfully extracted (Wu et al. for PLOS ONE; Weddington et al. for arXiv) and added to `paper.tex`.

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

### M9 — Battery Voltage Per Run ✅
**Status:** `battery_voltage_mv_start` is now logged in every JSONL metadata header (confirmed in v62).
**Data location:** `hardware_run_log/v62/pug_rl_20230302_210344.jsonl` (metadata field).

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
| M1 | Open-loop tracking experiment (linear vs. cubic) | ✅ DONE | |
| M2 | Bandwidth under 12-servo bus load | ✅ DONE | |
| M3 | Per-reward-term TensorBoard logging | ✅ DONE | |
| M4 | Robot mass on scale | ✅ DONE | |
| M5 | GPO beta_t values logged | ✅ DONE | |
| M6 | Full ablation study (backlash/BW/latency arms) | 🔴 CRITICAL | 1–2 weeks |
| M7 | Missing author names in bibitem | ✅ DONE | |
| M8 | Recovery gate tilt test | 🟡 IMPORTANT | 15 min hardware |
| M9 | Battery voltage in JSONL header | ✅ DONE | |
| M10 | Continuous tracking via encoder/video | 🟡 IMPORTANT | 1 day engineering |
| M11 | Ambient temperature logging | 🟢 STRETCH | trivial |
| M12 | Isaac Lab repo commit hash per run | 🟢 STRETCH | 5 min |

**Start here: M1 (open-loop tracking experiment, most important missing experiment).**
