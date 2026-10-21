# Hardware Run Log — Version 5 (v5)
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.


## 📌 Summary
- **Log File**: `pug_rl_20230302_210226.jsonl` (360+ steps, ~12s)
- **Status**: Tested velocity reset and duty factor fixes. Robot exhibited noticeable lateral drift (going sideways instead of forward) and spurious recovery gate triggers.

---

## ❌ What Was Wrong (Root Cause Analysis)

1. **Lateral Accelerometer Y-Axis Bias (+0.589 m/s²)**:
   - Hardware IMU had a persistent +0.589 m/s² Y-axis accelerometer offset (measured in `hw_characterisation.json`).
   - **Impact**: `vy_est` integrated to −0.15 to −0.33 m/s from step 1 even when stationary. Policy commanded asymmetric hip offsets to "correct" phantom lateral motion, causing sideways drift and net yaw torque (−1.35).

2. **Overly Conservative Recovery Roll Threshold (20.0°)**:
   - `_recover_roll_thresh` was set to 20.0°.
   - **Impact**: Physical trot strides naturally reached 21°–27° of body roll. The gate triggered false recoveries mid-stride, setting `cmd_vx = 0.0` and interrupting gait rhythm.

---

## ✅ What Was Correct
- Recovery exit velocity zeroing prevented rapid 0.75s recovery loops.
- Gait duty factor fix eliminated foot dragging during swing.
- `K_ROLL` sign correction improved roll stability.

---

## 🛠️ Changes Made (Fixes for v6)

1. **Zeroed Lateral Velocity Estimate (`vy_est`)**:
   - Added `self._lin_vel[1] = 0.0` after integration step to eliminate Y-axis accelerometer bias drift.
2. **Relaxed Recovery Roll Threshold**:
   - Increased `_recover_roll_thresh` from 20.0° to 30.0° to allow natural trot roll while preserving tilt safety.
