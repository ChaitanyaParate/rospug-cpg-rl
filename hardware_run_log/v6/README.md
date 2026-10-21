# Hardware Run Log — Version 6 (v6)
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.


## 📌 Summary
- **Log File**: `pug_rl_20230302_210136.jsonl` (401 steps, ~13s)
- **Status**: Tested `vy_est` zeroing & 30° roll threshold. Robot collapsed abruptly at step 12 (0.4s into run) and experienced repeated recovery triggers.

---

## ❌ What Was Wrong (Root Cause Analysis)

1. **Bug A — `GYRO_CLIP = 15.0 rad/s` Exceeded Training Distribution (Policy Panic)**:
   - Policy was trained in Isaac Lab with `ang_vel` noise σ=0.01 (typical values 1–3 rad/s).
   - At step 12, servo bus vibration produced a gyro spike of 71.7 rad/s. Clipped observation `(-15, 10, 15)` was **5× larger than training max**.
   - **Impact**: Policy panicked, saturating 44% of joint outputs in one step -> violent servo jerk -> physical fall within 0.4s.

2. **Bug B — `recovery_gyro_thresh = 80.0 rad/s` Triggered by Servo Vibration**:
   - 63 of 401 steps (16%) exceeded 80 rad/s while roll/pitch were completely normal (4°–16°).
   - **Impact**: Recovery gate fired on STM32 bus chatter rather than actual falls, setting `cmd_vx = 0.0` repeatedly.

3. **Bug C — Forward Velocity Estimate (`vx_est`) Corrupted by Roll-Induced Gravity Leak**:
   - Persistent 4°–5° roll leaked gravity into X-axis acceleration after `remove_gravity()`.
   - **Impact**: `vx_est` integrated to mean −0.099 m/s (policy believed it was moving backwards while commanded forward 0.2 m/s), leading to asymmetric hip force commands and a net yaw torque of −1.34.

---

## ✅ What Was Correct
- `vy_est` zeroing eliminated Y-axis lateral drift.
- 30° roll threshold permitted natural trot roll without false roll-gate triggers.

---

## 🛠️ Changes Made (Fixes for v7)

1. **Lowered `GYRO_CLIP` to 5.0 rad/s**:
   - Matches Isaac Lab training distribution (real trot body rotation < 3 rad/s). Rejects high-frequency servo vibration.
2. **Raised `recovery_gyro_thresh` to 200.0 rad/s**:
   - Ensures recovery gate relies primarily on pitch/roll tilt thresholds, preventing false triggers from vibration spikes.
3. **Zeroed Forward Velocity Estimate (`vx_est`)**:
   - Added `self._lin_vel[0] = 0.0` (zeroing all 3 velocity axes: `[vx, vy, vz] = [0, 0, 0]`) to remove roll-induced gravity leak corruption.
