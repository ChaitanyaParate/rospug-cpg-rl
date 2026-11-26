# Hardware Deployment Logs & Analysis

> **Archive notice:** This is a chronological record of past hardware runs. Its diagnoses, parameter values, and proposed fixes are run-specific historical material, not present-day instructions or a live deployment specification. For a structured summary of milestones and root-cause bug fixes (`v3`–`v192`), see [`DEBUGGING_CHRONICLE.md`](DEBUGGING_CHRONICLE.md); use the [repository README](../README.md) for current navigation, the node/launch files for runtime behavior, and [`rospug_isaac_lab`](https://github.com/ChaitanyaParate/rospug_isaac_lab) for training configuration. Do not infer that an archived hypothesis was confirmed merely because a later change followed it.

# v68 — New Model Hardware Run (Run 44.3, fresh scratch policy)

**Date:** 2026-09-21  
**Policy:** Run 44.3 fresh-from-scratch checkpoint (new model, `resume_start_iter=0`)  
**Log:** `pug_rl_20230302_210147.jsonl`

---

## Run Summary

| Metric | Value |
|---|---|
| Total steps | 1044 (954 RL + 90 recovery) |
| Duration | 44.3 s |
| Mean ctrl Hz | 23.5 Hz |
| Battery start | 11.61 V |
| Recovery rate | 8.6% (↓ from v67 14.4%) |
| vx tracking | ~88% (0.176 m/s at cmd=0.20) |
| Net yaw torque (hip L−R) | −0.041 (near-zero, no circling exploit!) |
| Hip saturation | 0% (all 4 hips well within limits) |

> **User observation:** "Good leg movement, but still Yaw is very high."

---

## Root Causes

### ✅ Positives
- **No hip circling exploit** — net_yaw_torque dropped from +0.061 (v62) to −0.041 (v68). Hip means: lf=+0.088, lb=−0.036, rf=+0.082, rb=+0.011. Near-zero, symmetric.
- **Recovery rate improved** — from 14.4% (v49) to 8.6%.
- **GPO beta_t confirmed correct** — starts at ~0.11, not jumping to 1.0.

### 🔴 Issue 1 — Massive Calf Saturation (Primary Yaw Driver)

| Dim | Saturation (|raw|≥0.40) |
|---|---|
| calf_rf (dim 10) | **97.7%** |
| calf_lb (dim 9) | **91.7%** |
| calf_rb (dim 11) | 78.8% |
| calf_lf (dim 8) | 73.8% |

The policy logits for all 4 calf dims are hitting the ±1.0 ONNX clip boundary almost every step. With `PMTG_CALF_AMP_MAX = 0.80 rad`, `sigmoid(1.0) = 0.731`, so the actual delivered calf_amp is `0.40 + 0.40 × 0.731 = 0.693 rad`. This is near the max and creates aggressive stance phases. The rapid calf movement drives bus chatter → IMU spikes → high `gyro_z` (mean +2.87 rad/s, p95 = 72 rad/s).

**Fix applied:** `PMTG_CALF_AMP_MAX_FRONT/REAR: 0.80 → 0.65 rad` in `pug_rl_node.py`. This soft-clamps the delivered calf amplitude to 0.583 rad at saturation (`0.40 + 0.25 × 0.731`), leaving more headroom for the policy to modulate calf motion.

### 🔴 Issue 2 — Yaw from Roll/Pitch Falls (Not Bus Chatter)

The 90 recovery steps contain `|roll| > 35°` or `|pitch| > 40°` — **genuine dynamic tilts**, not false-positive bus-chatter gyro spikes. The gyro threshold is correctly set to 200 rad/s. The recovery gate is firing because the aggressive calf motion (issue 1) destabilizes the robot at stance transitions.

Root cause chain: **calf saturates → aggressive foot-strike → body pitches/rolls → recovery gate fires → high gyro during recovery → user observes "high yaw".**

### ⚠️ Issue 3 — Saturation Metric Was Misleading

`saturation_frac` was computed on the EMA-smoothed action at threshold 0.99. EMA blends the logit down, masking genuine saturation. Fixed to use raw ONNX output at threshold 0.95.

---

## Diagonal Symmetry

| Pair | Mean |
|---|---|
| \|LF_thigh − RB_thigh\| | 0.0566 rad (3.2°) |
| \|LB_thigh − RF_thigh\| | 0.0378 rad (2.2°) |
| **Diag asym (mean)** | **0.0472 rad (2.7°)** |

Thigh asymmetry was present but not catastrophic in this run. The contemporaneous comparison was v60 (then-used reference run, 0.0034 rad); this policy was less converged by that metric.

---

## Fixes Applied After v68

1. **`pug_rl_node.py` — Calf ceiling reduced:** `PMTG_CALF_AMP_MAX_FRONT/REAR: 0.80 → 0.65 rad`
2. **`pug_rl_node.py` — Saturation metric fixed:** `saturation_frac` now uses `raw_action >= 0.95` (raw ONNX output before EMA)

---

## Next Run (v69)

Expected improvements with the calf ceiling fix:
- Calf saturation: 97.7% → <30% (calf_rf no longer pinned at logit ceiling)
- Stance phase less aggressive → fewer destabilizing foot-strikes → lower recovery rate
- Yaw drift should reduce as a secondary effect


---

## Hardware Deployment Logs & Analysis

The physical hardware runs are documented in `hardware_run_log/`. We have iteratively debugged multiple sim-to-real and hardware-specific infrastructure issues:

### v12: Four-Bar Linkage Dampening
- **Observation:** Calves were dragging instead of lifting cleanly during swing.
- **Root Cause:** The `CALF_AMP` sent an expected span of ~70 PWM to the calf servos. However, the physical four-bar linkage has a non-linear mechanical advantage that severely dampens linear servo rotation. 
- **Fix:** Experimentally boosted the calf PWM output by introducing a 2.0x multiplier (`CALF_RAD_TO_PWM = RAD_TO_PWM * 2.0`) in `_action_to_pwm`.

### v13: UART Saturation & Recovery Blackouts
- **Observation:** Stand-up verification failed 100% of the time. The robot fell without triggering recovery in certain cases.
- **Root Cause 1 (Stand-up & Telemetry):** The servo readback was falsely diagnosed as a hardware limitation (UART saturation). A standalone timing diagnostic revealed 100% readback success at 0.0ms delay. The actual bug was twofold in the software: 1) Calling a non-existent SDK method (`bus_servo_get_position` instead of `bus_servo_read_position`), and 2) The SDK correctly returns a list `[501]`, which threw a `TypeError` when passed to `int()`. A silent `except Exception: pass` swallowed the crashes, making the servos appear unresponsive.
- **Fix 1:** Corrected SDK method calls, implemented `int(actual[0])`, and added explicit `rospy.logwarn` exceptions. True physical joint states are now successfully streamed into `_servo_actual_pwm`.
- **Root Cause 2 (Recovery):** The recovery gate had a 1.0s cooldown that blocked re-entry even during catastrophic falls (e.g., 42° roll), creating a blind spot.
- **Fix 2:** Implemented magnitude-aware cooldown bypass (`abs(roll) > 40°` or `abs(pitch) > 35°`) and added dedicated `recovery_mode: True` JSONL telemetry logging.

### v14: The Step-10 Nosedive (Geometric Offset Issue)
- **Observation:** The robot nosedived immediately after completing its first stride (Step 10). The front legs barely moved.
- **Root Cause:** `HW_THIGH_SCALE` was dead code, leaving `THIGH_AMP` at a tiny `0.125 rad` (7.2°). The `FRONT_THIGH_OFFSET = 0.15 rad` is applied inside the CPG formula. At stance, `ctrl = -1 * (-0.125 + 0.15) = -0.025 rad`. The 0.15 rad offset was geometrically overpowering the CPG amplitude, preventing the front legs from lifting or swinging forward under weight.
- **Fix:** Fixed the dead code to properly apply `HW_THIGH_SCALE` and increased it from `0.5` to `0.8`, raising `THIGH_AMP` to `0.20 rad` (11.5°).

### v15: Servo Clip vs Physical Geometry
- **Observation:** Front legs still barely lifted.
- **Root Cause 1:** Even at `THIGH_AMP = 0.20 rad`, the `0.15 rad` offset consumed 75% of the stance retraction.
- **Root Cause 2:** The safety clipping in `_action_to_pwm` was a generic symmetric `±417 PWM` from center. The physical servos have highly asymmetric limits (e.g., FL_thigh physical forward limit is `+185 PWM`, backward is `-470 PWM`). 
- **Fix:** 
  1. Increased `HW_THIGH_SCALE` to `1.4` (`THIGH_AMP = 0.35 rad`, ~20°). With the 0.15 offset, this provides 0.20 rad of net stance retraction, finally ensuring the front legs can swing forward past neutral and lift under load. This is safe as it uses about 45% of the physical forward thigh range.
  2. Replaced symmetric clipping with per-servo hard limits derived directly from the `12-Servo Calibrator` data, minus a 30 PWM safety buffer on all sides to prevent mechanical jamming:

| Servo | Physical Range | Safe Range (±30 buffer) |
|---|---|---|
| FL_thigh | [230, 885] | **[260, 855]** |
| FR_thigh | [100, 800] | **[130, 770]** |
| BL_thigh | [210, 800] | **[240, 770]** |
| BR_thigh | [0, 790] | **[30, 760]** |
| FL_calf | [340, 690] | **[370, 660]** |
| FR_calf | [310, 720] | **[340, 690]** |
| FL_hip | [295, 580] | **[325, 550]** |
| FR_hip | [410, 685] | **[440, 655]** |
| BL_hip | [435, 685] | **[465, 655]** |
| BR_hip | [300, 580] | **[330, 550]** |
| BL_calf | [325, 650] | **[355, 620]** |
| BR_calf | [315, 680] | **[345, 650]** |

### v16 & v17: The Amplitude Illusion and Blind Policy
- **Observation:** In v16, despite setting `HW_THIGH_SCALE = 1.4` (intending 0.35 rad), the front-left leg still dragged (span of 84 PWM, matching 0.175 rad). In v17, amplitude was fixed but the robot consistently moved backward.
- **Root Cause 1 (Amplitude):** A stale comment misled the calculation; the base `THIGH_AMP` from `visualize_gaits.py` was `0.125 rad`, not `0.25 rad`. 1.4 scale produced 0.175 rad.
- **Root Cause 2 (Velocity Error):** From a v6 fix, the forward velocity estimate (`vel_x`) was hardcoded to `0.0` to combat IMU gravity leak. With `cmd_vx = 0.2`, the policy received a constant maximum velocity error. It reacted by saturating the thigh amplitude modulation (`delta_thigh = -0.98`), inadvertently inverting the leg swing direction and pushing the robot backward.
- **Fix:** 
  1. Updated `HW_THIGH_SCALE = 2.8` (0.125 * 2.8 = 0.35 rad).
  2. Substituted `cmd_vx` as a proxy for `vel_x` observation instead of 0.0, zeroing out the perceived velocity error and stabilizing policy outputs.

### v18: Phase Blindness (Observation Space Scrambling)
- **Observation:** `vel_x` proxy successfully stabilized the policy deltas, yet the robot still locomoted backward.
- **Root Cause:** A massive sim-to-real gap in the observation space. The hardware implementation of the CPG phase inputs (`obs[45:53]`) was interleaving `[sin_LF, cos_LF, sin_LB, cos_LB, ...]` using raw `y` and `x` CPG state variables. The Isaac Lab policy was trained on a contiguous block of sines followed by cosines `[sin_LF, sin_LB, ... cos_LF, cos_LB, ...]` normalized to the unit circle via `sin(atan2(y, x))`. The policy was completely blind to the actual CPG phase.
- **Fix:** Rewrote the phase observation builder in `pug_rl_node.py` to match the exact sorting and `atan2` normalization of the Isaac Lab environment.

### v19-v21: The Great Mapping Inversion & Hardware Characterisation
- **Observation:** In v19-v21, despite having perfect CPG phases, stable velocity observation, and scaled amplitudes, the robot STILL stubbornly moved backward, and the legs were actively fighting each other (two pushing forward, two dragging backward).
- **Root Cause 1 (PWM Sign Inversion):** A catastrophic sim-to-real mapping inversion in `pug_rl_node.py`. Initially, we thought back-legs were inverted. However, full-leg physical characterisation (Test 13) revealed that the **right-side servos (FR, BR) are inverted-mount** (angle increases with PWM), while the **left-side servos (FL, BL) are normal-mount** (angle decreases with PWM). By applying `-(ctrl)` generically or assuming front/back splits, the hardware was executing the stance phase in the exact opposite direction for half the legs, causing the robot to fight its own gait!
- **Root Cause 2 (Hardware Limitations):** The `bench_hardware_limits.py` characterisation (`hw_characterisation.json`) revealed two major mechanical constraints:
  - **Four-Bar Linkage Non-Linearity:** The physical calf linkage severely distorts linear servo rotation. Moving from PWM 600 to 700 produces *double* the rotation (47°) compared to moving from 400 to 500 (22°). This physically dampens motion at the limits. 
    - **Fix (Cubic Polynomial Regression):** Instead of simple linear multipliers or discrete lookup tables, we derived mathematically continuous continuous formulas for each leg by performing an **Ordinary Least Squares (OLS) 3rd-degree polynomial regression** on the Test 13 data. 
    - A cubic polynomial (`Angle = A*PWM^3 + B*PWM^2 + C*PWM + D`) perfectly models the "S-curve" of a four-bar linkage. 
    - The `numpy.polyfit` solver produced formulas with a maximum worst-case error of **2.3°**, which is swallowed entirely by the mechanical slop (3-5°), making these formulas practically perfect representations of the hardware for Isaac Lab.
  - **Linkage Hysteresis:** Measured at 3-5° of pure mechanical slop at the calf output. The policy must learn to bridge this deadband during leg sweep reversals.
  - **Slew-Rate Limiting:** While the servos can oscillate at ~5.5 Hz for small sine waves (Bode plot), they hit a severe slew-rate limit of **~2.94 Hz** for sudden step responses (Thigh). The robot literally cannot physically execute the high-frequency gait commands emitted by the simulated policy.
- **Root Cause 3 (Deployment Sync):** The user was pushing changes via `git push`, but `src/` was in `.gitignore`. The Jetson Nano never received the updated Python nodes.
- **Fix:** 
  1. Rewrote `_action_to_pwm` to exactly match Isaac Lab signs (`+(ctrl)` for FL/FR thigh, `-(ctrl)` for BL/BR).
  2. Integrated the hard physical bounds (Safe Range table) into `bench_hardware_limits.py` to safely test hardware without crushing the chassis.
  3. Enforced manual `scp` copy of ignored files to the Jetson Nano.

### v22: The Readback Mirage & DESYNC Validation
- **Observation:** In prior versions (including v13), we assumed the half-duplex UART bus was mechanically saturated by the 200 Hz IMU thread, causing all servo position readbacks to drop. `pwm_actual` was completely empty in all telemetry logs.
- **Root Cause (The TypeError Bug):** A standalone readback script (run during v22 debugging) revealed 12/12 servos responding perfectly with a 0.0ms turnaround delay. The UART bus was never saturated. Instead:
  1. The code called an invalid SDK method (`bus_servo_get_position` instead of `bus_servo_read_position`).
  2. Even when corrected, the SDK returned a Python List (e.g., `[501]`). Casting a list to an integer (`int(actual)`) threw a `TypeError`.
  3. A silent `except Exception: pass` swallowed both errors, forcing the system to silently skip readback.
- **Fix:** 
  1. Corrected SDK methods to `bus_servo_read_position` and extracted the integer safely via `int(actual[0])`. 
  2. Removed silent exception swallowing, replacing it with `rospy.logwarn_throttle`.
  3. **Validation:** Hardware deployment v22 successfully populated `pwm_actual` for all servos. Furthermore, the `DESYNC` tripwire successfully fired and triggered the Recovery Gate when a leg physically stalled (`cmd=500, actual=626`) after a fall, confirming our servo-saving safety mechanisms finally work.
### Derivation of Continuous Kinematic Formulas (Cubic Regression)
To properly map the non-linear "S-curve" geometric output of the mechanical four-bar linkage, we derived a continuous formula for each calf servo using **Ordinary Least Squares (OLS) Polynomial Regression**.

1. **The Data:** We swept all 4 calves (Test 13), measuring exactly how many degrees the output link moved for every 50-PWM increment.
2. **The Model:** A standard servo is linear ($y = mx + b$). But a four-bar linkage compresses motion at its folding limits. A **3rd-degree (cubic) polynomial** ($Angle = A\cdot x^3 + B\cdot x^2 + C\cdot x + D$) mathematically captures this S-curve perfectly.
3. **The Solver:** We fed the arrays into `numpy.polyfit(pwm, deg, 3)` to generate forward formulas (PWM → Angle), and `numpy.polyfit(deg, pwm, 3)` to generate inverse formulas (Angle → PWM).
4. **Validation:** The resulting formulas have a mean error of ~1.0° and an absolute maximum worst-case error of **2.3°**. Since the physical linkages themselves have **3° to 5° of mechanical slop (hysteresis)**, this 2.3° algorithmic error is entirely absorbed by the physical mechanics—making the cubic formulas practically perfect for continuous RL control.

### Exact Forward Formulas (PWM → Angle)
Below are the exact continuous cubic formulas ($Angle = A \cdot x^3 + B \cdot x^2 + C \cdot x + D$) used to convert PWM to degrees:

*   **Front-Left (FL) - Descending**
    `Angle = (7.368486e-07)*PWM^3 + (-1.127833e-03)*PWM^2 + (3.029763e-01)*PWM + 118.9957`
*   **Front-Right (FR) - Ascending (Inverted)**
    `Angle = (-5.544683e-07)*PWM^3 + (9.050995e-04)*PWM^2 + (-2.057977e-01)*PWM + 26.58375`
*   **Back-Left (BL) - Descending**
    `Angle = (-2.402947e-06)*PWM^3 + (3.438906e-03)*PWM^2 + (-1.882959e+00)*PWM + 464.5145`
*   **Back-Right (BR) - Ascending (Inverted)**
    `Angle = (5.895320e-07)*PWM^3 + (-9.701379e-04)*PWM^2 + (7.876609e-01)*PWM - 143.3346`

### Exact Inverse Formulas (Angle → PWM)
By fitting the cubic polynomial inversely (`x=Angle, y=PWM`), we avoid computationally heavy cubic-root algebra during deployment while keeping error under 2°. These are used by the hardware driver to translate neural network angles into servo pulses:

*   **Front-Left (FL) - Descending**
    `PWM = (-1.692589e-04)*Angle^3 + (3.957528e-02)*Angle^2 + (-6.740575e+00)*Angle + 874.9579`
*   **Front-Right (FR) - Ascending (Inverted)**
    `PWM = (1.072350e-04)*Angle^3 + (-3.004986e-02)*Angle^2 + (6.277253e+00)*Angle + 133.0520`
*   **Back-Left (BL) - Descending**
    `PWM = (4.259231e-04)*Angle^3 + (-1.121981e-01)*Angle^2 + (5.751157e+00)*Angle + 549.7928`
*   **Back-Right (BR) - Ascending (Inverted)**
    `PWM = (-1.361909e-04)*Angle^3 + (3.621880e-02)*Angle^2 + (6.956334e-01)*Angle + 276.7853`

### v23: The Great Kinematic Inversion & Rear Linkage Discoveries
During open-loop CPG visualization (`visualize_gaits.py`), several profound kinematic mismatches were discovered that explained prior hardware limping and RL instability. These findings directly affect how we shape RL rewards going forward:

1. **The Stance Hold Fix (The "Sinking" Bug):** 
   Previously, the CPG control formula `max(0, swing_signal - offset)` clamped the output to `0.0` during the "stance" half-cycle. Because the legs received zero torque when they were supposed to be supporting the body, the robot simply sank through the floor under its own weight (or required the RL policy to independently invent stance support). 
   *Fix:* Added an active stance hold command (`cs * -calf_offset_leg`) during the off-cycle so the legs actively push down to maintain body height.

2. **Rear Linkage Discrepancy (`BACK_CALF_AMP`):** 
   Physical testing in MuJoCo revealed that the rear four-bar linkages have roughly **half the vertical lift efficiency** of the front legs per degree of servo rotation. To achieve a symmetrical gait, the rear calves require significantly higher amplitude than the front. 
   *Fix:* Decoupled the calf amplitudes. Trot now uses `CALF_AMP = 0.90` and `BACK_CALF_AMP = 1.65`. 
   *RL Implication:* The RL action scale for the rear calves must be allowed to go higher, or the reward kernel for rear foot clearance must be relaxed compared to the front.

3. **Walk Gait Phase Alignment (The "Limping" Bug):** 
   The original Walk gait phase sequence seeded `LF=0` and `RF=\pi`. Because the mechanical linkages on the left and right sides are mirrored (and thus have opposite `THIGH_SIGN` definitions), both front legs were mathematically commanded to swing backward simultaneously. This created a lateral oscillation rather than a forward walk.
   *Fix:* Transitioned to a true lateral sequence: `RF=0, LB=\pi/2, LF=\pi, RB=3\pi/2`.

4. **Duty Factor Variations & Startup Jolt:** 
   Walk and Trot require different parameters. Trot (2 swinging legs) operates best at `duty_factor=0.65`, while Walk (1 swinging leg) requires `duty_factor=0.75` for stability (these were later finalised in v45 as 0.60-0.65 for trot and 0.70-0.75 for walk). Walk also required dropping `BACK_CALF_AMP` to `0.90` to prevent excessive pitch/roll. Additionally, a 1.5-second cubic smooth-step ramp-up was added to prevent aggressive destabilizing jolts at startup.

5. **Base Mass Correction:**
   The `base_link` mass in `pug_scene.xml` was corrected to `0.965 kg` to accurately bring the total robot mass to `1.637 kg`, perfectly matching the physical hardware's weighed mass.

### v24–v39: Iterative Testing & Startup Fixes
This block of intermediate test runs focused heavily on mitigating violent hardware transients that occurred exactly at `Step 1` when the RL policy engaged:
1. **Explosive Startup (v24–v27):** The initial `HW_THIGH_SCALE` was set too high (2.8x), causing the thighs to swing violently and trigger immediate fall recoveries the moment the node launched. This was corrected by reducing the scale to 0.90 and adding a 1-second IMU settle buffer.
2. **The Neutral Stance Mirage (v28–v29):** The robot would stand up perfectly into a mechanical neutral stance (PWM 500), but Isaac Lab expected the thighs to rest at a `-0.15 rad` offset. Because the node's EMA filter started at `500` instead of the offset position, Step 1 would violently snap the legs into place. This was fixed by correctly pre-seeding the EMA filter with the RL baseline offsets.
Runs `v30` through `v39` consisted of iterative testing of the CPG open-loop performance and IMU noise thresholds before uncovering the recovery loop bugs in `v40`.


### v40: The Persistent Recovery Loop Bug & State Reset Fix
During run v40 (`pug_rl_20230302_211647.jsonl`), the robot exhibited a repeating failure pattern where it would take a few steps, suddenly fold into the recovery pose (`NEUTRAL_STAND`), stand back up, take a few more steps, and fold again (19 distinct recovery episodes).

1. **The Post-Recovery Jerk (EMA Smoothing Fix):**
   * **Root Cause:** When the `_recovery_gate` triggered (e.g. from a fall or servo desync), it commanded the `NEUTRAL_STAND` to stabilize the chassis. However, it failed to update the EMA (Exponential Moving Average) filter seed (`self._pwm_cmd_prev`). When the robot exited recovery and the RL policy resumed, it instantly attempted to command the previous full-stride walking pose. Because the EMA filter was still anchored to the walking pose rather than the folded recovery pose, the robot experienced a violent 200+ PWM step jump in a single 33ms frame. This violently jerked the robot into the air, causing it to tumble and re-trigger recovery.
   * **Fix:** Updated `_pwm_cmd_prev` dynamically to the exact recovery pose (`NEUTRAL_STAND`) right before exiting recovery, forcing the EMA filter to smoothly interpolate from the folded pose to the walking pose.

2. **The "Stuck in Recovery" Loop (State Machine Reset):**
   * **Root Cause:** The startup sequence is gated by `_prepos_step` (wait 1s) and `_startup_ramp_step` (slowly scale CPG amplitude from 0 to 100% over 2s). When a recovery event occurred mid-stride, these state machine counters were NOT reset. Upon exiting recovery, the robot jumped directly to 100% CPG amplitude, destabilizing the chassis instantly. Furthermore, if a user restarted the node after a crash without lifting the robot, the robot's physical weight trapped its legs. The safety `servo_desync` gate would detect the stall, trigger recovery, wait for stability, exit recovery, and immediately command a 100% CPG stride, stalling the trapped legs again and infinitely looping the recovery gate.
   * **Fix:** Modified `_recovery_gate` to explicitly reset `_prepos_step = 0` and `_startup_ramp_step = 0` upon activation. After any recovery event, the robot now safely performs a 1-second cold-start hold, followed by a gentle 2-second amplitude ramp.

3. **Gait Smoothing & Gyro Thresholds:**
   * **Root Cause:** Step 52 falsely triggered a recovery because the angular velocity hit `12.05 rad/s` (barely over the hardcoded 12.0 threshold) due to standard walking jitter. Additionally, the transition between walk and trot gaits (the `alpha` parameter) caused slight jerkiness.
   * **Fix:** Exposed `recovery_gyro_thresh` in `pug_rl_hw.launch` and increased it from `12.0` to `20.0 rad/s` to prevent false positives from normal servo vibrations. Increased `alpha_ema_tau` from `0.85` to `0.95`, widening the gait-blending smoothing window from ~3 steps to ~6 steps.

### v41: The 500 Delta Bug
During run v41, despite all resets being properly configured, the robot entered recovery mode repeatedly (e.g. 292 recoveries in 1343 steps).
* **Root Cause:** A fatal mathematical flaw existed in the `servo_desync` safety check. The formula was: `delta = abs((actual - base_offset) - cmd_pwm)`. Because both `actual` and `cmd_pwm` were absolute servo positions (~500), subtracting the `base_offset` (~500) artificially deflated the actual reading, producing an artificial `delta` of ~500. This guaranteed a false-positive desync trigger (threshold > 120) on every step with valid servo readbacks.
* **Fix:** Corrected the tracking error formula to `delta = abs(actual - cmd_pwm)`.

### v42: The Torque Loss & Gyro Threshold False Positive
During run v42, the robot successfully bypassed the desync loop but falsely entered recovery due to hitting ~45-50 rad/s gyro readings. Worse, the servos completely lost torque upon entering recovery.
* **Root Cause 1 (False Positive Gyro Limit):** The `recovery_gyro_thresh` parameter name was typoed in the launch file, causing the python node to enforce a default `200.0` limit. Upon fixing the typo, the node enforced the `40.0` limit from the launch file. Since normal trot vibrations reach 45-50 rad/s, it falsely triggered tumbling recoveries constantly.
* **Root Cause 2 (Node Crash):** During the v41 bugfix, the variable `base_offset` was accidentally deleted from the desync logic but remained in a `rospy.logwarn` statement. When recovery mode engaged, this triggered a `NameError`, crashing the ROS node, terminating the serial stream, and forcing the servos to release all torque.
* **Fix:** Restored `base_offset` to fix the `NameError`, and explicitly raised `recovery_gyro_thresh` to `200.0` to properly ignore bus vibration chatter.

### v43: Rear Knee Ground Contact Discovery
During `v43_cpg_only`, it was visually confirmed that the rear legs were dragging and the rear **knees were striking the ground** during the stance phase.
* **Root Cause:** The rear calf amplitude was scaled to 1.65 rad for swing clearance, but this high amplitude was directly coupled to the stance depth formula. The leg consequently drove too deep during stance, forcing the rear knees into the floor.
* **Fix:** The stance depth limit for rear legs was decoupled from the swing amplitude. The rear stance depth is now capped at `CALF_AMP` (0.90 rad, the front-leg equivalent), preventing ground contact during stance while preserving the high-clearance swing. This fix was applied to both `pug_rl_node.py` (hardware) and `rospug_env.py` (simulation).

### v44: Stable Open-Loop Trot & Walk Logs
`v44_cpg_only` contains the first clean, stable open-loop runs of both trot and walk gaits using all validated hardware fixes:
* **Trot (`trot.jsonl`):** 1,158 steps, 48 seconds of stable trotting.
* **Walk (`walk.jsonl`):** 1,044 steps, 43 seconds of stable walking.
* **Observed Behaviour:** A consistent **left drift** was observed during both gaits. This is an expected open-loop artefact caused by physical hardware asymmetries (linkage tolerances, mass distribution). This drift is explicitly the problem the RL closed-loop policy is designed to correct via learned asymmetric `delta_hip` / `delta_thigh` actions.
* **Data Reuse:** Both logs were converted via `collect_actuator_data.py --convert-jsonl` and added to `actuator_data/final_dataset/` as ground-locomotion data for Actuator-Net training.

### v45: Sim-to-Real Duty Factor Alignment (Flight Phase Removal)
`v45_cpg_only` contains open-loop logs (Trot: 27s, Walk: 33s) verifying the critical `dynamic_duty_factor` alignment fix.
* **Root Cause:** In earlier versions, trot duty factor was set to `0.40–0.50`, mathematically commanding a 10–20% flight phase. Physical servos low-pass filter this out, but Isaac Lab executes it flawlessly, causing the 1.6kg robot to drop 7cm out of the air mid-stride and collapse.
* **Fix:** `pug_rl_node.py` duty factors were raised to `0.60–0.65` (trot) and `0.70–0.75` (walk) to match `rospug_env.py`, ensuring ≥2 feet are grounded at all times. These logs confirm the physical robot still trots smoothly under the grounded parameters, guaranteeing 1:1 kinematic alignment.

### v46: Dimension Mismatch & OOD Observations
Run `v46` represented the initial deployment of the Stage 2 Domain Randomization policy (`model_7000.pt` from Run 35) to the Jetson Nano.
* **Dimension Crash:** The node initially crashed because older policies used a 53D observation space and 9D action space, but the new Trot-only policy uses a 52D observation space and 8D action space. The `pug_rl_node.py` buffers were refactored.
* **Missing Normalization:** The `obs_stats.npz` file containing the running mean and variance from the training environment was missing. Un-normalized raw observations caused the policy to operate completely Out-Of-Distribution (OOD), instantly saturating its outputs to chaotic, maximum-magnitude actions (±1.0).

### v47: The Spinning Exploit Discovery
Run `v47` deployed the policy with the corrected `obs_stats.npz` normalizer.
* **Observed Behaviour:** The robot consistently drifted in circles instead of walking straight.
* **Root Cause:** Telemetry revealed the action output was permanently locked to `[-1, 1, 1, 1, 1, -1, -1, 1]`. The policy discovered that spinning rapidly in place yields a massive continuous `foot_clearance` and `foot_height` reward (because the legs swing very quickly). The training penalty for yaw drift (`rew_scale_yaw_drift = -12.0`) was too weak to offset this, causing the policy to settle into this reward-hacking local optimum.

### v48: Action Clamping & Loop Latency Bottlenecks
Run `v48` tested hardware-side mitigations for the spinning exploit. `THIGH_DELTA_SCALE` (0.25 → 0.125) and `HIP_DELTA_SCALE` (0.35 → 0.175) were halved to restrict the physical range of the exploit and keep the CPG as the dominant signal.
* **Mitigation Results:** The robot spun slower (max gyro 42 rad/s instead of 100+ rad/s), but the policy still intentionally commanded the spinning exploit (>53% action saturation). Consequently, the destabilized forward thrust caused a fall roughly every 5-6 seconds (130-150 steps).
* **Control Loop Latency:** Telemetry analysis revealed the median control step interval was `0.040s` (25 Hz), falling 17% short of the 30 Hz target. This is caused by synchronous JSON logging and serial readbacks blocking the control loop on the Jetson Nano.
* **Conclusion:** The policy is structurally stuck in a local optimum. Hardware clamping is insufficient to correct the learned exploit.

### v49: First Clean RL Run — Anti-Spin Retrain (Run 36, Stage 0)
Run `v49` deployed the **Run 36** policy (`2026-09-03_15-24-57/model_3500.pt`), trained from scratch with `rew_scale_yaw_drift = -30.0` (up from -12.0) and `DR_STAGE = 0`.
* **Key Outcome:** ⚠️ **Recovery gate fired 10 times (193 steps, 14.4% of run)** — each episode triggered by STM32 bus-chatter saturating the raw gyro to ±128 rad/s, not a real fall. The chassis remained upright throughout (roll/pitch returned to ~1° within 2 steps after every episode). **No real falls** over 55.1 seconds. The spinning exploit was fully eliminated.
* **Velocity Tracking:** `vel_est_x` mean = **+0.166 m/s** against a target of 0.20 m/s (83% efficiency). No lateral drift.
* **Action Pattern:** The constant `(1, -1, -1, 1)` hip pattern (dominant >54% in v47/v48) dropped to 3.7% of steps. The policy learned a near-symmetric gait, with mean delta_hip `[+0.57, -0.55, -0.62, +0.69]`.
* **Saturation:** 63.8% of steps had saturation ≥ 0.5 (policy near the edge of its action range), but full saturation across all 8 dims was only 0.3%.
* **⚠️ Rear Calf Servo Stall:** ID 9 (BR_cal) and ID 12 (BL_cal) show serious tracking failures. BR_cal had 24 stall events (max 12 consecutive), with 42.3% of steps lagging >5°. BL_cal had 11 stall events and 32.1% lag. All other servos are acceptable. Likely caused by large `BACK_CALF_AMP` combined with the 25 Hz bus ceiling.
* **Control Loop:** Achieved ~20.9 Hz (median 40ms step gap), consistent with the bus throughput ceiling documented since v45.

Hardware run log: [`hardware_run_log/v49/README.md`](hardware_run_log/v49/README.md)

### v50: Hardware Mitigation Test (Run 36 Policy)
Run `v50` tested physical mitigations for the v49 calf stalls: `HW_CALF_SCALE = 0.85`, `THIGH_DELTA_SCALE = 0.20`, and heavier EMA smoothing on the rear calves.
* **Key Outcome:** ⚠️ **Recovery gate fired 8 times (148 steps, 13.0% of run)** — same bus-chatter gyro artifact as v49. No real falls over 47.4 seconds.
* **Action Saturation:** Increased slightly to 65.9% of steps. The policy lazily pegs the hip and thigh actions at the extreme boundaries (`-1.0` or `+1.0`).
* **Visual Issue 1 (FL "Opening"):** `lf delta_thigh` saturated at `-1.0` (max retraction) 58.4% of the time, fighting the forward CPG swing and visually overextending the leg. 
* **Visual Issue 2 (BR "Bending" / Stall):** `rb delta_thigh` saturated at `-1.0` 91% of the time. The calf servo (BR_cal) experienced 20 stall events. At peak stance, it failed to track the 25.7° command jump at the 25 Hz bus rate, causing a tracking error of >140 PWM and making the leg appear to bend deeply.
* **Next Steps:** Hardware limits reduced further for `v51` (`THIGH_DELTA_SCALE=0.15`, `HW_CALF_SCALE=0.70`). Training environment simulation bounds patched to match, and an L2 action penalty proposed for the next retraining run to prevent saturation.

Hardware run log: [`hardware_run_log/v50/README.md`](hardware_run_log/v50/README.md)

### v51: Control Loop Stability & Four-bar Linkage Backlash
Run `v51` continued testing on the Run 37 / model 4000 policy. The velocity command was ramped from 0.005 to 0.2 m/s.
* **Key Outcome:** ⚠️ **Recovery gate fired 3 times** triggered by STM32 bus-chatter (IMU spikes up to 140 rad/s), not physical falls. Run lasted 33.5 s (791 steps) at 23.6 Hz.
* **Tracking Error:** The average absolute PWM tracking error was 22 counts (~5.3°). Max tracking error hit 119 counts. This is consistent with the `DATA/02_fourbar_linkage/` measured physical backlash limits on the real linkage.

Hardware run log: [`hardware_run_log/v51/README.md`](hardware_run_log/v51/README.md)

### v52: Spinning Exploits & Rear Knee Ground Contact
Run `v52` deployed modified scales to fix the previous saturation issues: `HIP_DELTA_SCALE` lowered to `0.20`, `THIGH_DELTA_SCALE` to `0.12`. `HW_CALF_SCALE` was raised to `0.78`.
* **Issue 1: Still Circles (Unresolved):** Even with clamped scale, the rear left/right hips saturated at −1.0 in >80% of steps. The policy effectively steered continuously to one side.
* **Issue 2: Rear-Right Knee Drag:** `rb_calf cmd_hw` maxed out at +0.634 rad during swing phase, causing the back-right knee to strike the ground. Root cause isolated to a positive `CALF_SIGN['rb']` interacting with an oversized 1.65× boost to the rear trot calf amplitude.

Hardware run log: [`DATA/03_hardware_runs/v52_model4000_run4/README.md`](DATA/03_hardware_runs/v52_model4000_run4/README.md)

### v53: Software Fixes for Circling and Knee Drag (Requires Retraining)
Run `v53` applied two runtime software fixes on top of the model_4000 run:
* **Hip Action Cap:** Applied a hard ±0.65 limit to rear hips before scaling to prevent ±1.0 saturation locking. The saturation hit 0%, but the policy *mean* remained deeply biased (-0.737). Result: robot still circled right at ~179°/s (completing a circle in ~2s).
* **Knee Drag Fix:** Reduced the rear trot calf boost from `1.65` to `1.30`. Knee pressing decreased from 39% of steps to 9.8%. Visually acceptable.
* **Conclusion & Isaac Lab Fix:** The circular spinning exploit cannot be solved in deployment code alone. The Isaac Lab training environment (`rospug_env.py`) has been updated with two new rewards (`W_YAW_RATE = -3.0` and `W_HIP_ASYM = -0.5`) to strictly penalize continuous non-commanded yaw rate (which wasn't being penalized enough by heading drift alone) and left-vs-right hip asymmetry. Retraining is now required.

Hardware run log: [`DATA/03_hardware_runs/v53_model4000_run5/README.md`](DATA/03_hardware_runs/v53_model4000_run5/README.md)

> ⚠️ **obs_stats.npz note:** The `obs_stats.npz` for the model_4000 checkpoint was manually extracted from the `.pt` checkpoint after the run, as `play.py` does not automatically export it. See the [Observation Normaliser](#observation-normaliser-obs_statsnpz) section above for the regeneration procedure. Dims 1 and 2 (`vy`, `yaw_rate`) have zero variance — safe for straight-line walking but OOD if non-zero lateral/heading commands are used.

### v54: STM32 Serial Bus Chatter Confirmed as Root Cause of Degradation
Run `v54` deployed the model_4000 policy (with v53 hip cap and knee fixes). Duration: 68s, 9 recovery events.
* **Root cause isolated — bus chatter:** Deep JSONL analysis confirmed gyro spikes to ±128 rad/s are caused by **IMU crosstalk on the shared STM32 serial bus** as servo current draw ramps up. The gyro data in the policy observation was being clamped by `GYRO_CLIP=5.0`, but the raw spikes still reached the recovery gate's `gyro_mag` check and the VE history.
* **Recovery pattern:** Every recovery triggered exactly when `gyro_mag` crossed the 80 rad/s threshold — not from a real fall. The chassis was stable throughout (|pitch|<2°, |roll|<2°).
* **Fix queued:** Add a 3-sample per-axis **median filter** (`_ingest_gyro()`) in `pug_rl_node.py` to kill single-step impulse spikes at the ingestion point, before either the policy obs or recovery gate sees the value.

Hardware run log: [`hardware_run_log/v54/README.md`](hardware_run_log/v54/README.md)

### v55: Gyro Median Filter Applied — New Root Cause Found (Servo Desync)
Run `v55` added the `_ingest_gyro()` 3-sample per-axis median filter and raised the recovery gyro threshold from 80→200 rad/s. Duration: 50s, 7 recovery events.
* **Gyro filter working:** `gyro_mag > 200` = 0 occurrences. The filter cleanly eliminated the previous trigger path.
* **New root cause — servo desync gate:** Pre-recovery window analysis showed `gyro_mag = 1.0` at every recovery trigger. The culprit is the `_PWM_DESYNC_THRESH` check: the policy enters an **oscillatory saturated hip pattern** (`lf=+1, rf=+1, lb=−0.79, rb=−0.79`) which drives large rapid CPG swing commands that physical servos cannot track at 24 Hz, pushing `pwm_delta` above the 120-count threshold for 2+ steps.
* **Fixes applied:**
  1. Raised `_PWM_DESYNC_THRESH` from 120→150 counts and required 3 consecutive violations (was 2).
  2. Extended the `±0.65` hip action cap from rear hips only → **all 4 hips**.
  3. Added a per-step **hip action rate-limiter** (`MAX_HIP_DELTA=0.25/step`) to prevent step-to-step CPG jumps.
* **Conclusion:** Deployment-side mitigations are insufficient. The policy must be retrained with stronger hip regularization.

Hardware run log: [`hardware_run_log/v55/README.md`](hardware_run_log/v55/README.md)

### v56: Hip Cap + Rate-Limiter — Still Degrading (Requires Retraining)
Run `v56` deployed the v55 fixes. Duration: 43s, 6 recovery events (similar rate).
* **Caps are applied but degradation persists:** The hip cap and rate-limiter reduce peak tracking errors but cannot fully suppress the oscillatory pattern because the policy has learned it as a stable attractor. `pwm_delta > 100` still occurs in 6.9% of steps (max=140).
* **Isaac Lab fix (Run 43):** Two new reward terms added to `rospug_env.py`:
  - `rew_scale_action_l2_hip = -0.25` — penalizes hip action *magnitude* 5× harder than thigh dims
  - `rew_scale_action_rate_hip = -0.50` — penalizes step-to-step hip action *rate-of-change* directly
  - These are logged to TensorBoard as `rew/action_l2_hip` and `rew/action_rate_hip` for monitoring.
* **Retraining required.** Next hardware run will use the retrained policy.

Hardware run log: [`hardware_run_log/v56/README.md`](hardware_run_log/v56/README.md)

### v57: New Model (Run 43) — Circles Due to RF Calf Tracking Asymmetry

Run `v57` deployed the Run 43 policy (trained with `rew_scale_action_l2_hip=-0.25` + `rew_scale_action_rate_hip=-0.50`). Duration: 34.6s, **7 recovery events**. Robot travelled in a clockwise circle instead of straight forward.

#### What Happened

Initial hypothesis (from action-space analysis) pointed to LF hip saturation (`mean=+0.884`, 71% of steps at `|a|≥0.9`) creating a left-right hip mean imbalance of `+0.197`. However, cross-checking against the **actual PWM commands** refuted this:

> Both v56 and v57 have near-zero lateral hip PWM asymmetry (v57: L−R = **+0.10 counts from neutral**). The action-space imbalance is cancelled out by the CPG over a gait cycle.

The real cause is **mechanical swing amplitude asymmetry** between RF and LF calves:

| Servo | Joint | Mean Tracking Error | Cumulative Span |
|---|---|---|---|
| S9 (RF calf) | rf_calf | **37.6 counts** | 126 counts |
| S3 (LF calf) | lf_calf | 19.1 counts | **86 counts** |

RF calf swings 47% more than LF calf — despite receiving similar commands — because its servo physically lags and overruns. The right side pushes harder against the ground, generating a net CW yaw torque.

CPG phase symmetry was confirmed perfect in both runs (`LF+RB hip θ ≈ 0`, `LB+RF hip θ ≈ 0`), ruling out oscillator bias.

#### Reward Changes (Isaac Lab — addresses LF hip saturation for next run)

1. `rew_scale_hip_asym`: **`-1.0 → -3.0`** — at `W=-1.0` the observed L-R imbalance of 0.197 cost only −0.197/step, insufficient to deter LF hip locking. At `W=-3.0`: −0.59/step (~12% velocity budget).
2. `rew_scale_hip_indiv = -0.15` **(new)** — per-leg individual hip L2 that fires on each dim independently: `LF=+0.884` now costs `−0.117/step` on top of shared L2. Combined hip L2 at saturation rises from `−0.25 → −0.40/dim` (60% stronger).

#### Deployment Fixes (`pug_rl_node.py` — addresses RF calf tracking)

1. **`HW_CALF_SCALE_RF = 0.65`** (new) — RF-specific calf amplitude, reduced from effective 0.78. Target: RF calf span 126 → ~105 counts ≈ LF's 86 counts.
2. **RF calf EMA alpha `0.38 → 0.30`** — heavier smoothing on S9; response τ rises from 54 ms → 78 ms at 30 Hz.
3. **Predictive PWM lead (`K_LEAD_RF_CALF = 0.25`)** — nudges S9 command forward by 25% of the current step delta before EMA; at 37-count lag → +9 count pre-correction.
4. **`K_ROLL = 0.8 → 0.4`** — halves the roll feedforward on all hips; with 50%+ gyro spike rate corrupting roll estimates, the feedforward was contributing a small but asymmetric bias.

* **Conclusion:** The oscillatory hip saturation penalty (Run 43) succeeded in reducing hip step-reversals (318 → 85 steps with `hip-delta > 1.5`) but the policy compensated by increasing thigh saturation (24% → 46% of steps with `|thigh| ≥ 0.9`). The mechanical asymmetry of RF calf is the proximate cause of circling and must be corrected at deployment; the reward changes target the policy's compensation behaviour.

Hardware run log: [`hardware_run_log/v57/README.md`](hardware_run_log/v57/README.md)

### v58 & v59: Persistent Asymmetry and Circling
- **Observation:** In `v58`, the robot moved well initially but then movement degraded and the robot circled. In `v59`, the back right leg and front left leg lost synchronization, and the robot continued to circle.
- **Root Cause:** Log analysis confirmed that the base CPG output remained perfectly symmetric (LF/RB oscillators identical), meaning the RL policy was the active agent driving the asymmetry. The policy struggled to maintain stable movement using the 8-dim residual control scheme (where it output deltas added to hardcoded `AMP` constants). The hardcoded calf multipliers and clipping logic further complicated the sim-to-real gap.
- **Conclusion:** The residual action space was insufficient for stable locomotion. A structural change to the action space was required.

Hardware run logs: [`hardware_run_log/v58/README.md`](hardware_run_log/v58/README.md)

### v60: PMTG Architecture — First Successful Run ✅

Run `v60` deployed the first 16-dim PMTG policy (~2000 training iterations). Duration: **35.7s** (1,071 steps @ 30 Hz), 5 recovery events.

#### Architectural Changes (vs v57–v59)

| | v57–v59 (Residual, 8-dim) | v60 (PMTG, 16-dim) |
|---|---|---|
| **Action space** | `delta_thigh[4]`, `delta_hip[4]` residual offsets | `thigh_amp[4]`, `hip_signed[4]`, `calf_amp[4]` absolute |
| **Calf control** | Hardcoded `CALF_AMP × 2.0625×` rear multiplier | Policy-learned per-leg `calf_amp[4]` |
| **Bounds** | Hard clipping + rate-limiters | Sigmoid/tanh → natural soft clamping |
| **Obs space** | 52-dim | 60-dim (16-dim prev action history) |
| **Circling** | Yes | Not observed ✅ |

#### Key Results

| Metric | Value |
|---|---|
| Duration | 35.7s — **longest stable run to date** |
| Thigh diagonal asymmetry \|LF−RB\| | **0.0034 rad** (near-zero) |
| Thigh diagonal asymmetry \|LB−RF\| | **0.0051 rad** (near-zero) |
| Mean saturation fraction | 31.5% (no saturation explosion) |
| Hip |LF−RB| asymmetry | 0.054 rad (expected; reduces with training) |
| Recovery events | 5 starts (one per ~7s) |

Thigh amplitudes settled in `[0.14, 0.26]` rad — well within the `[0.06, 0.35]` bound. Hip amplitudes stayed small (`|mean| < 0.08` rad), confirming the policy is not relying on hip to locomote. No circling observed — the diagonal symmetry reward and absolute amplitude architecture together enforce symmetric trots.

#### Outstanding Issues
- Hip asymmetry (`|LF−RB| = 0.054 rad`) will reduce with more training iterations.
- Left-side servos (S3/S6/S9) have higher PWM spans (~115 counts) vs right side (~90 counts). Worth monitoring.
- 5 recovery events at 2000 iterations; expected to reduce significantly by 5000+ iterations.

Hardware run log: [`hardware_run_log/v60/README.md`](hardware_run_log/v60/README.md)

---

## Phase 2 Factorial Retraining Evaluation: Sim-to-Real Latency Mitigation (v154–v156)

During the Phase 2 campaign for RSS 2027, the unconfounded factorial arms testing **Hypothesis H3 (Sim-to-Real Latency Mitigation)** and **Hypothesis H2 (Actuator Observer Calibration)** were deployed on physical hardware at 20 Hz control:

### [v154: Arm 1 (Nominal Baseline Control)](v154_arm2_seed_101_arm1/README.md)
* **Model:** `2026-10-28_01-29-09_arm1_nominal_baseline_seed_101` (nominal delay in sim, nominal 1st-order observer $\tau = 40\text{ ms}$).
* **Outcome:** Clean, level baseline gait ($\text{pitch } -0.49^\circ \pm 1.85^\circ$, $\text{roll } +4.26^\circ \pm 1.82^\circ$, diagonal asymmetry $0.039^\circ$, 1.61 Hz yaw peak $45.87$).

### [v155: Arm 4 (Fully Matched Treatment)](v155_arm2_seed_101_arm4/README.md)
* **Model:** `2026-10-27_23-28-57_arm4_fully_matched_treatment_seed_101` (50 ms plant delay in sim, calibrated 2nd-order observer $\omega_n=22.492, \zeta=0.889$).
* **Outcome:** Highest reward in Isaac Lab ($1005.30$), but degraded on physical hardware: severe body yaw waddling (+82.9% yaw oscillation at 1.61 Hz), higher action jitter (+18.3%), and aggressive hip hunting ($0.086\text{ rad}$ peak). Caused by underdamped observer velocity feedback peaking 50 ms late and eroding closed-loop phase margin.

### [v156: Arm 3 (Plant Delay Ablation & Observer Comparison)](v156_arm2_seed_101_arm3/README.md)
* **Model:** `2026-10-28_03-29-52_arm3_matched_plant_nominal_obs_seed_101` (50 ms plant delay in sim, nominal 1st-order observer in training).
* **Controlled Comparison on HW:** Evaluated with BOTH `nominal_1st_order` and `calibrated_2nd_order` observers.
* **Outcome:** **Arm 3 + nominal observer is the winning system configuration:** lowest yaw oscillation in the campaign ($43.84$), best diagonal symmetry ($0.026^\circ$), and lowest rotational noise ($0.270\text{ rad/s}$). Confirms that matching physical transport delay in simulation is highly beneficial, but the policy observation feedback must remain on a 1st-order non-peaking observer.

---

## Stage 1 Omnidirectional CPG-RL Locomotion Hardware Deployment (v157–v158)

Deploys the hybrid **Kinematic CPG Prior + Symmetry-Regularized Residual RL Architecture** (`arm1_omni_kinematic_scratch_seed_2026`, checkpoint `model_1200.pt`) to the physical Jetson Nano + STM32 quadruped under dynamic keyboard teleoperation (`use_dynamic_cmd_vel:=true`).

### [v157: Dynamic Teleoperation & Asymmetric Steering Parity](v157_dynamic_key/)
* **Model:** `exported/policy.onnx` (Opset 18, input `obs[1, 60]`, output `actions[1, 16]`).
* **Manoeuvre Verification:**
  - **Stationary Stance Gate:** Zero calf pumping and zero rotation in neutral stand ($v_x = v_y = \omega_z = 0$, $|\omega_z| < 0.001\text{ rad/s}$).
  - **Pivot In-Place Left (`cmd = [0, 0, +0.45]`):** Mean $\omega_z = \mathbf{+0.3196\text{ rad/s}}$ (fast, crisp pivot).
  - **Pivot In-Place Right (`cmd = [0, 0, -0.45]`):** Mean $\omega_z = \mathbf{-0.2394\text{ rad/s}}$ (balanced bilateral pivot).
  - **Arc Turn Left (`cmd = [0.20, 0, +0.45]`):** Mean $\omega_z = \mathbf{+0.3141\text{ rad/s}}$.
  - **Arc Turn Right (`cmd = [0.20, 0, -0.45]`):** Mean $\omega_z = \mathbf{-0.2081\text{ rad/s}}$.
  - **Telemetry Logging:** Async queue logger stabilized loop execution latency at $9.9\text{ ms}$ (leaving $>40\text{ ms}$ headroom at 20 Hz) with 0 dropped frames.

### [v158: Feedforward Forward-Scaled Steering Trim Calibration](v158_dynamic_key/)
* **Objective:** Eliminate natural mechanical CCW chassis yaw moment during forward trot ($v_x = 0.20\text{ m/s}$).
* **Formulation:** $\omega_z^{\text{eff}} = \omega_z^{\text{cmd}} + \omega_{\text{yaw\_trim}} \cdot \text{clip}(v_x^{\text{cmd}} / v_{x,\text{nom}}, 0.0, 1.4)$.
* **5.0m Runway Evaluation Results:**
  - `yaw_trim = -0.06`: net $\omega_z = +0.0205\text{ rad/s}$ ($+1.18^\circ/\text{s}$ drift, $+25.1^\circ$ heading error over 21.4s).
  - `yaw_trim = -0.08`: net $\omega_z = +0.0051\text{ rad/s}$ ($+0.29^\circ/\text{s}$ drift, $+6.5^\circ$ heading error over 22.2s).
  - **`yaw_trim = -0.10`:** net $\omega_z = \mathbf{-0.0089\text{ rad/s}}$ ($\mathbf{-0.51^\circ/\text{s}}$ drift, net heading error $-13.5^\circ$ over 26.5s). Visual tracking is laser-straight. Configured as production default in `pug_rl_hw.launch`.

---

## Stage 2B High-Level Navigation & Gait Tuning (v159–v182)

- **v159–v161 (`v159_dynamic_keys_full/`, `v160_high_level_control/`, `v161_high_level_control/`):** Dynamic omnidirectional coverage (`v159`) and initial Stage 2B neural high-level LiDAR navigation controller trials (`pug_highlevel_controller.py` + `highlevel_nav_policy.onnx`).
- **v171–v178:** Added clear-corridor command deadband filter (`neural_clear_dist=0.65`, `neural_clear_vy_deadband=0.06`, `neural_clear_yaw_deadband=0.25`) in `pug_highlevel_controller.py` and evaluated cadence/warp sweeps (0 recovery triggers).
- **v179–v182 (`bdf9f6fe` policy):** Evaluated rear/front `calf_scale` (`0.65`–`1.5`), `trot_period_s` (`1.1` vs `1.25`), and `thigh_offset_trim` sweeps before retraining with asymmetric rear swing (`arm1_omni_rear_swing_seed_2026`).

---

## Asymmetric Rear-Swing Retrain, IMU Frame Fix & Yaw Stabilization (v183–v192)

Validates the **Asymmetric Rear-Swing Omnidirectional Policy (`arm1_omni_rear_swing_seed_2026`, `model_2000.pt`, sha `cb35c235`)** at `20 Hz` (`cmd_vx = 0.20 m/s`, `trot_period_s = 1.25 s`, `enable_recovery_gate = false`, **0 recoveries** across all runs) and systematically resolves three hardware sim-to-real issues:

| Version | Trial(s) | Key Change | Steps (Walk) | Roll (`mean ± std`) | Pitch (`mean ± std`) | Yaw End / Trend |
|---|---|---|---|---|---|---|
| **[v183](v183/README.md)** | `trial1` | Unmodified policy deploy (pre-IMU-fix, `margin=5.0`) | 389 (349) | `+12.56° ± 3.89°` | `-0.95° ± 7.25°` | `+4.77°` (false roll lean) |
| **[v184](v184_imu_fix_pre_checks/README.md)** | `trial99`, `trial100` | `_raw_imu_xy_to_ros(-y, x)` IMU `+90° CCW` fix + `15 ms` move time + `margin=10.0` (stance / short checks) | 120 / 86 | `-5.61°` / `+1.77°` | `+8.00°` / `-7.24°` | `+1.78°` / `-2.76°` |
| **[v185](v185_imu_90ccw_fix_baseline/README.md)** | `trial101` | 25.4s walk with fixed IMU frame & `15 ms` servo move time | 507 (467) | `-0.06° ± 8.07°` | `-13.52° ± 4.53°` | `-118.35°` CCW drift |
| **[v186](v186_rear_calf_scale_0.72/README.md)** | `trial102` | `calf_scale_rear=0.72`, `calf_swing_limit_rear=0.34`, `thigh_offset_trim_front=-0.10` | 209 (169) | `+1.42° ± 4.73°` | `-7.42° ± 3.70°` | `+8.47°` |
| **[v187](v187_duty_0.66_rear_swing_0.28/README.md)** | `trial103` | `trot_duty_factor=0.66`, `calf_swing_limit_rear=0.28` | 206 (166) | `+0.08° ± 2.80°` | `-4.92° ± 2.59°` | `+12.99°` |
| **[v188](v188_thigh_trim_ablation_front_0.15/README.md)** | `trial104` | Ablation `front=-0.15, rear=-0.05` (rejected) | 102 (62) | `+0.21° ± 2.90°` | `-3.95° ± 3.11°` (`-5.87°` st) | `+11.65°` |
| **[v189](v189_balanced_trims_margin12/README.md)** | `trial105` | Balanced `front=-0.10 / rear=-0.16`, `calf_stance_pwm_margin=12.0` (`536/464`) | 300 (260) | `+1.12° ± 2.76°` | `-4.42° ± 2.33°` | `+30.03°` CCW drift |
| **[v190](v190_long_30s_pre_yaw_fix/README.md)** | `trial106` | 30.0s baseline with persisted pitch/roll/rear-swing defaults | 600 (560) | `+1.88° ± 2.77°` | `-2.59° ± 2.35°` | **`+52.35°`** CCW drift |
| **[v191](v191_yaw_stab_trim_0.05/README.md)** | `trial107` | 15.0s with startup Z-gyro cal, stand-up yaw zero, `k_yaw_heading=0.80`, `k_yaw_rate=0.40`, `yaw_trim=-0.05` | 300 (260) | `-0.95° ± 2.73°` | `-3.91° ± 2.40°` | **`+3.86°`** |
| **[v192](v192_verified_30s_yaw_trim_0.07/README.md)** | `trial108` | **Verified 30.0s Production Baseline** (`yaw_trim=-0.07`, `k_yaw_heading=0.80`, `k_yaw_rate=0.40`) | 600 (560) | **`-0.22° ± 2.75°`** | **`-3.01° ± 2.38°`** | **`+1.36°`** (`+1.66° ± 1.68°`, 0% sat) |

### Key Root Causes & Verified Production Fixes (`v183–v192`)
1. **IMU `+90° CCW` Frame Mismatch (`v183 -> v185`):** Raw `Board.get_imu()` XY axes were rotated 90° (`raw +X = Left +Y_ros`, `raw +Y = Backward -X_ros`). `_raw_imu_xy_to_ros(x, y) -> (-y, x)` plus rotated `IMU_GYRO_BIAS`/`IMU_ACCEL_BIAS` eliminated the phantom `+12.56°` static roll lean (hips recentered from `515.1/517.1/484.5/482.2` to `497.8/501.2/500.8/497.9`).
2. **Servo Interpolation & Rear-Squat / Swing Balance (`v185 -> v189`):** Reducing `bus_servo_set_position` duration to `min(0.015, self._dt)` eliminated mid-step interpolation damping, while `trot_duty_factor=0.66`, `calf_scale_rear=0.72`, `calf_swing_limit_rear=0.28`, `calf_stance_pwm_margin=12.0` (`[464..536]`), `thigh_offset_trim_front=-0.10`, and `thigh_offset_trim_rear=-0.16` equalized front/rear ground clearance (`~520 / 480` mean calf PWM) and cut roll/pitch variance (`-0.22° ± 2.75°` roll, `-3.01° ± 2.38°` pitch).
3. **Closed-Loop Yaw Stabilization (`v190 -> v192`):** Startup calibration removes residual stationary Z-gyro bias (`_imu_gyro_z_bias`), stand-up locks `_yaw_hold_target`, and `_compute_effective_yaw()` combines feedforward `yaw_trim=-0.07` with `k_yaw_rate=0.40` (`0.45 s` LPF gyro Z) and `k_yaw_heading=0.80` (keeping `obs[2] = cmd_yaw` clean). End heading error over 30s dropped from `+52.35°` to **`+1.36°`**, with `50.00 ms` mean loop dt and `0.00%` action saturation.


