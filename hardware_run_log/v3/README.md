# Hardware Run Log — Version 3 (v3)
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.


## 📌 Summary
- **Log File**: `pug_rl_20230302_215941.jsonl` (1,057 steps, 57s)
- **Status**: **Major milestone — 57 seconds with ZERO falls!** Quadruped maintained upright stability but exhibited twitching, turning in place, and minimal forward progress.

---

## ❌ What Was Wrong (Root Cause Analysis)

1. **Bug 9 — `vz` Stuck at −1.5 m/s (Gravity Subtraction Leak)**:
   - `vel_est.z` hit the −1.5 m/s clip limit at step 6 and remained saturated for all 57s.
   - **Impact**: `remove_gravity()` failed to eliminate vertical acceleration leakage during stationary/trot motion, tricking the policy into believing it was in perpetual free-fall.

2. **Bug 10 — Servo Bus Chatter Coupling into IMU Gyro**:
   - Chassis-mounted IMU experienced high-frequency mechanical vibration from 30Hz servo commands (`gyro_mag` mean = 42.5 rad/s, max = 151.8 rad/s).
   - **Impact**: Policy was trained on Isaac Lab with gyro rarely exceeding 5 rad/s. Receiving 8–30× larger noisy inputs caused output panic (54.8% action saturation).

3. **Bug 11 — Systematic Yaw Torque Bias (Net Yaw = −1.07)**:
   - Left hips averaged negative (backward offset), right hips averaged positive (forward offset).
   - **Impact**: Robot turned continuously to the left, caused as a secondary effect of corrupted velocity/gyro observations.

---

## ✅ What Was Correct
- First run with corrected sign conventions, neutral offsets, and standard CPG amplitudes.
- **Zero falls across 57 seconds** of continuous execution.
- Telemetry confirmed stable inference time (<0.5 ms) and 30 Hz loop timing.

---

## 🛠️ Changes Made (Fixes for v4)

1. **Zeroed Vertical Velocity Estimate**:
   - Added `self._lin_vel[2] = 0.0` after integration to prevent Z-axis gravity leak corruption.
2. **Angular Velocity Observation Clipping (`GYRO_CLIP`)**:
   - Clamped `obs[6:9]` angular velocities to `±15.0 rad/s` before feeding to policy, filtering out high-frequency chassis vibration while preserving macro body rotations.
3. **Hardware Guardrails & Protection**:
   - Added stand-up servo communication verification on startup.
   - Added stuck-servo `pwm_delta` recovery gate trigger (>120 PWM threshold).
