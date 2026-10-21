# Hardware Run Log — Version 7 (v7)
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.


## 📌 Summary
- **Log File**: `pug_rl_20230302_210128.jsonl` (641 steps, 21.3s)
- **Status**: Tested `GYRO_CLIP = 5.0`, `gyro_thresh = 200.0`, and pure command tracking `lin_vel = [0, 0, 0]`. Achieved clean 21-second execution with mean action saturation dropped to **5.2%**. However, robot still spun left and pitch collapses occurred.

---

## ❌ What Was Wrong (Root Cause Analysis)

1. **`HIP_SIGN` Sim-to-Real Inversion Bug (Root Cause of Yaw Bias)**:
   - Comprehensive sign audit against Isaac Lab `cpg.py` revealed a fundamental sign mismatch in `visualize_gaits.py`:
     - **Isaac Lab `cpg.py`**: `HIP_SIGN = {'lf': +1, 'lb': -1, 'rf': +1, 'rb': -1}` (Front/Back grouping)
     - **Hardware `visualize_gaits.py`**: `HIP_SIGN = {'lf': -1, 'lb': -1, 'rf': +1, 'rb': +1}` (Left/Right grouping)
   - **Impact**: `lf` (+1 vs -1) and `rb` (-1 vs +1) hip signs were inverted on hardware! Every time policy commanded LF hip to sweep backward for propulsion, hardware swept it forward (braking). This generated the persistent net yaw torque (−1.05 to −1.35) observed across v5, v6, and v7.

2. **Pitch Collapses & Slippage**:
   - Secondary effect of asymmetric hip propulsion: ground contact timing became uneven, leading to leg slippage and pitch excursions (>25°).

---

## ✅ What Was Correct
- **`GYRO_CLIP = 5.0 rad/s` worked perfectly**: Mean action saturation dropped from 35% (v6) to **5.2%** (v7). Zero output saturation in the first 11 steps.
- **`gyro_thresh = 200.0 rad/s` eliminated false recovery triggers**: Gate no longer fired on servo chatter.
- **Velocity zeroing (`[0, 0, 0]`) provided stable baseline**: Eliminated phantom velocity drift.
- **CPG trot phase symmetry verified**: LF/RB in-phase, LB/RF in-phase.

---

## 🛠️ Changes Made (Fixes for v8)

1. **Corrected `HIP_SIGN` in `visualize_gaits.py`**:
   - Changed `HIP_SIGN` to `{'lf': +1, 'lb': -1, 'rf': +1, 'rb': -1}`, bringing deployment code into 100% parity with Isaac Lab training setup.
