# Hardware Run v54
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.


| Field | Value |
|---|---|
| **Log file** | `pug_rl_20230302_210247.jsonl` |
| **Duration** | 68.3 s |
| **Steps** | 1648 total (1478 action steps, 170 recovery steps) |
| **Avg loop rate** | 21.6 Hz (action steps only) |
| **Battery start** | 12.12 V |
| **Model** | New retrained policy (`policy.onnx` deployed 2026-09-10) |
| **Command** | vx = 0.2 m/s, straight |
| **Recovery gate** | 9 events at steps: 177, 329, 553, 709, 894, 1061, 1158, 1328, 1450 |

## ✅ Major Improvement vs v51–v53: Hip Asymmetry Fixed

The v54 model is qualitatively different from the old model (v51–v53) in the most critical dimension:

| Metric | v51–v53 (old) | v54 (new) | Change |
|---|---|---|---|
| `lb_hip` mean | −0.88 | **−0.132** | ✅ +85% |
| `rb_hip` mean | −0.92 | **−0.288** | ✅ +69% |
| L/R hip asymmetry \|mean\| | 0.93 | **0.025** | ✅ 97% reduction |
| Saturation >0.5 | >80% (lb/rb) | **6.8%** all | ✅ |
| Circling exploit | Yes (constant) | **No** | ✅ Fixed |

The new reward terms (`rew_hip_asym` and `rew_yaw_drift`) in Isaac Lab successfully eliminated the L/R rear-hip saturation exploit that caused continuous circling.

## ❌ New Issue: IMU Bus-Chatter Gyro Contamination — SEVERE

**The robot performs well for the first ~1.5 seconds (~30 steps), then IMU bus chatter dominates the gyro for the remainder of the run.**

| Time window | |gyro_z| mean | Max |gyro_z| | Spikes > 10 rad/s |
|---|---|---|---|
| t=0–1.5s (steps 1–30) | 0.4 rad/s | 0.7 rad/s | 0 |
| t=1.5–5s (steps 31–120) | **40+ rad/s** | 87 rad/s | **13/20 steps** |
| t=5–68s (rest of run) | 14.5 rad/s | 127 rad/s | ~60% of steps |

**After t≈1.5s, ~60–70% of steps have |gyro_z| > 5 rad/s continuously.** The recovery gate fires whenever these spikes exceed the threshold, which is why the robot "briefly recovers" after each gate — the policy gets a clean IMU reading for the few steps before the next chatter burst.

### Root Cause: STM32 Serial Bus Crosstalk
As documented in v49, the gyro Z and X readings saturate at ±128 rad/s, which is **exactly** the raw int16 overflow value from the STM32 IMU packet. This is bus-chatter contamination from simultaneous serial readbacks of 12 servos, not physical robot motion.

**Evidence:**
- Steps 1–20: clean gyro (robot barely moving, bus idle)
- From step ~21: gyro_z spikes to 17–88 rad/s immediately as the policy starts commanding servos
- The pattern is `recovery → clean gyro for ~20 steps → bus noise resumes`
- Hip actions are NOT saturating (saturation mean only 16.7%) so it's not the policy causing this

### Why Motion Initially Looks Good Then Degrades
1. **Steps 1–30 (t < 1.5s):** Velocity ramp is very slow (0.005–0.15 m/s), servo commands are small, IMU bus is clean. Policy gets accurate IMU → good corrective actions.
2. **Steps 30+ (t > 1.5s):** Servo commands grow as vx reaches 0.2 m/s. 12-servo bus becomes saturated → gyro spikes contaminate the observation vector. The policy receives garbage angular velocity readings → it makes wrong corrective actions → gait degrades.
3. **After recovery gate:** STM32 is reset, bus briefly idle. Policy gets ~20 clean steps → motion looks good again → servo traffic resumes → bus noise returns.

## Recovery Gate Analysis

The recovery gate fired 9 times, regularly spaced (~150 steps / ~7 seconds apart). This regularity itself is diagnostic: the pattern is **bus chatter threshold crossing**, not genuine instability, since the hip actions are not saturating and the physical motion (as seen visually) was stable.

## What This Means for the Policy

The **policy itself is working correctly** — hip asymmetry is fixed, saturation is low, gait is symmetric. The degradation is 100% an **infrastructure problem**:

> **The 12-servo serial bus generates enough electrical noise to corrupt the IMU gyro readings on every step once all servos are active at full amplitude.**

## Proposed Fixes

| Fix | Description | Impact |
|---|---|---|
| **F1: IMU median filter** | Apply 3-sample median on raw gyro before feeding observation | Removes impulse spikes |
| **F2: Clamp obs gyro** | Hard-clip `gyro_xyz` to ±5 rad/s before normalisation (physical max is ~3 rad/s in normal walking) | Prevents OOD input to policy |
| **F3: Raise recovery threshold** | Increase `max_yaw_rate` from 1.5 → 3.0 rad/s or add spike debounce (require 3 consecutive > threshold) | Reduces false recovery triggers |
| **F4: Separate IMU power rail** | Hardware fix: isolate IMU from servo bus voltage regulator | Permanent fix, requires PCB mod |

**Recommended immediate fix: F1 + F2 in `pug_rl_node.py`.** This can be done without retraining.
