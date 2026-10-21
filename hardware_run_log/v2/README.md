# Hardware Run Log — Version 2 (v2)
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.


## 📌 Summary
- **Log File**: `pug_rl_20230302_211339.jsonl` (>2000 steps, ~45s)
- **Status**: Initial baseline deployment of ONNX policy on Jetson Nano. High crash frequency and violent pitch oscillations.

---

## ❌ What Was Wrong (Root Cause Analysis)

1. **Ghost Actuator Bug (50% CPG Amplitude Scaling)**:
   - Hardware node applied an ad-hoc 50% scaling to CPG thigh/calf amplitudes.
   - **Impact**: The policy observed legs moving far less than commanded, causing it to violently saturate actions and trigger backflips.

2. **Inverted Thigh Sign Conventions**:
   - Thigh signs in `_action_to_pwm` were inverted relative to URDF/MuJoCo kinematics.
   - **Impact**: Quadruped attempted to walk backwards when forward velocity was commanded.

3. **Missing `default_joint_pos` Offset**:
   - `pug_rl_node.py` did not apply default standing joint angle offsets before converting to PWM.
   - **Impact**: ~0.15 rad front thigh position error causing violent forward/backward pitching.

4. **IMU Quaternion Reconstruction Bug**:
   - Complementary filter topic or driver sent empty/corrupted orientation quaternions (`roll=0.0°`, `pitch=0.0°`).
   - **Impact**: RL policy was blind to robot body tilt.

---

## ✅ What Was Correct
- ROS driver communication with HTS-30HS serial bus servos was established at ~50 Hz.
- ONNX Runtime inference pipeline operated reliably on Jetson Nano (<1 ms inference latency).
- JSONL telemetry recording was active and capturing per-step hardware state.

---

## 🛠️ Changes Made (Fixes for v3)

1. **Removed 50% Amplitude Scale**:
   - Set `THIGH_AMP = 0.125` and `CALF_AMP = 0.36` natively in CPG code matching simulation.
2. **Corrected Thigh Sign Mapping**:
   - Fixed `_action_to_pwm` thigh directional signs (Left: PWM↓ = forward, Right: PWM↑ = forward).
3. **Added `default_joint_pos` Offset**:
   - Explicitly added neutral joint offsets in `pug_rl_node.py` matching Isaac Lab `target_pos = ctrl + default`.
4. **IMU Quaternion Fallback**:
   - Added accelerometer-based roll/pitch fallback in `pug_rl_node.py` to ensure valid body tilt observations.
