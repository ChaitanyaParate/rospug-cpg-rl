# Hardware Run Log — Version 4 (v4)
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.


## 📌 Summary
- **Log File**: `pug_rl_20230302_210927.jsonl` (1,722 steps, 95s)
- **Status**: Extended deployment test (95 seconds). Robot remained upright overall but suffered from rapid recovery gate cycles (~0.75s frequency) and noticeable foot dragging.

---

## ❌ What Was Wrong (Root Cause Analysis)

1. **Bug 12 — Residual IMU Velocity Error on Recovery Exit**:
   - Tumbles accumulated phantom horizontal velocity (`vx_est ~0.20 m/s`). Upon recovery completion, `_lin_vel` was not reset before handing back control to RL.
   - **Impact**: Policy saw a 40× velocity error relative to `cmd_vx = 0.005 m/s`, panicked, and re-triggered recovery within 0.5s (72 triggers in 95s).

2. **Bug 13 — CPG Duty Factor Ignored `gait_id` (Foot Dragging)**:
   - `_cpg_to_joints()` hardcoded dynamic duty factor to Walk parameters (~0.75), ignoring `gait_id = 1` (Trot).
   - **Impact**: Trot swing phase was compressed into 25% of the cycle, holding calf joints straight (`cmd = 0.0`) for 75% of the stride and dragging feet on the floor.

3. **Bug 14 — Inverted Roll Compensation (`K_ROLL`) Sign**:
   - Left legs subtracted `K_ROLL * roll` (`-=`) instead of adding (`+=`).
   - **Impact**: When rolling right, CPG pulled left legs up instead of pushing down, fighting RL roll correction and driving roll oscillations.

4. **Over-sensitive Gyro Recovery Gate**:
   - Recovery gate threshold was set to `80.0 rad/s`.
   - **Impact**: High-frequency servo bus chatter occasionally hit 80+ rad/s, causing false recovery triggers when the robot was upright.

---

## ✅ What Was Correct
- `GYRO_CLIP = 15.0 rad/s` successfully prevented policy output saturation during normal trotting.
- `vz = 0.0` zeroing eliminated vertical velocity drift.
- Stand-up protection and telemetry logging functioned without failure.

---

## 🛠️ Changes Made (Fixes for v5)

1. **Velocity Reset on Recovery Completion**:
   - Added explicit `self._lin_vel[:] = 0.0` when exiting recovery mode.
2. **Gait-Dependent Dynamic Duty Factor**:
   - Restored speed-scaled duty factor formula matching simulation (`0.50 - 0.25*v` for Trot, `0.75 - 0.375*v` for Walk).
3. **Fixed `K_ROLL` Sign**:
   - Aligned roll compensation sign with `rospug_env.py`.
