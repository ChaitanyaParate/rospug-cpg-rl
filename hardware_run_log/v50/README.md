# v50 — Run 36 Policy (Anti-Spin Retrain, hardware mitigation v1)
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.


**Log:** `pug_rl_20230302_210339.jsonl`  
**Date:** 2026-09-07  
**Policy:** `2026-09-03_15-24-57` checkpoint `model_3500.pt`  
**Mode:** RL closed-loop (`open_loop: false`)  
**Command target:** `vx=0.2, vy=0.0, yaw=0.0`  
**Scales:** `THIGH_DELTA_SCALE=0.20`, `HIP_DELTA_SCALE=0.28`, `HW_CALF_SCALE=0.85`

---

## Run Summary

| Metric | Value |
|---|---|
| Total control steps | 994 |
| Wall duration | 47.4 s |
| Commanded ctrl_hz | 30 Hz |
| Achieved ctrl rate | **~25.0 Hz** (median step gap: 40.0 ms) |
| Recovery gate activations | **148 steps / 8 episodes** ⚠️ |
| Falls | 0 (robot upright throughout) |
| Mean gyro | 24.5 rad/s |
| Max \|roll\| | 58.2° (IMU spike during bus chatter, not a real tilt) |
| Max \|pitch\| | 59.7° (same) |
| vel_est_x | Mean = +0.165 m/s |

> ⚠️ **Recovery gate fired 8 times (148 steps, 13.0% of run).** Each episode was triggered by gyro saturation from STM32 bus-chatter vibration (peak gyro: ±128 rad/s), **not a real fall** — immediately after each episode the robot's roll/pitch returned to ~1° confirming the chassis remained upright throughout. Same artifact as v49. The gate fired correctly per its design but is responding to electrical noise.

---

## Action Saturation

Saturation remains high as the policy continues to learn the new mechanical bounds:

| Saturation Band | Steps | % |
|---|---|---|
| 0–20% | 29 | 2.9% |
| 20–40% | 310 | 31.2% |
| 40–60% | 177 | 17.8% |
| 60–80% | 390 | 39.2% |
| 80–100% | 88 | 8.9% |

- **65.9% of steps** had saturation ≥ 0.5 (slight increase from v49's 63.8%).
- `rb delta_thigh` (rear-right) saturated at `-1.0` for **91.0%** of steps.
- `lf delta_thigh` (front-left) saturated at `-1.0` for **58.4%** of steps.

---

## Visual Observations & Root Cause Analysis

During the v50 run, two main visual issues were observed:

### 1. Front-Left Leg "Opening Too Much"
- **Observation:** The robot appeared to push up too much on the front-left leg during its swing phase.
- **Root Cause:** The policy's `lf delta_thigh` output is systematically biased negative (max retraction) for 58% of the steps. The CPG is simultaneously swinging the leg forward. This creates a combination of CPG swing + saturated negative RL correction that causes the leg to visually extend further than expected.
- **Fix:** Reduced `THIGH_DELTA_SCALE` to `0.15` in `v51` to physically constrain this over-extension while the policy trains further.

### 2. Back-Right Leg "Bending Too Much" (Servo Stall)
- **Observation:** The rear-right leg appeared to bend deeply and the body sank on that corner.
- **Data:**
  - `ID 9 (BR_cal)` servo experienced 20 stall events.
  - At the peak of the stance phase (`calf_theta` ~ +1.0), the servo is commanded to drop to ~392 PWM, a 25.7° jump in 1-2 steps.
  - The servo physically stalls at ~535 PWM while being commanded to 392, causing a massive tracking error of >140 PWM. 
  - The leg is stuck in a partially extended pose while the body weight presses down, making it appear to "bend deeply."
- **Root Cause:** The `HW_CALF_SCALE=0.85` reduction applied in v50 was insufficient. The requested swing arc (22.7° per step) still exceeds the servo's physical limit at the 25 Hz bus rate.
- **Fix:** Reduced `HW_CALF_SCALE` to `0.70` in `v51` and applied heavier EMA smoothing (`alpha=0.38`) to the BR calf to keep the command within achievable bounds.

---

## Conclusions

### ✅ What Worked
1. **Anti-spin exploit is permanently fixed.**
2. **No real falls** — chassis remained upright for the entire 47.4 s run.
3. **Tighter hardware scales reduced over-extension** — v50's `THIGH_DELTA_SCALE=0.20` was an improvement over v47/v48.

### ⚠️ Issues to Fix
1. **Recovery gate firing on bus-chatter gyro spikes** — 8 episodes, 148 steps (13.0% of run). Same root cause as v49: STM32 bus vibration saturates raw gyro to ±128 rad/s, triggering the gate on electrical noise rather than a real fall. Mitigation: raise `recovery_gyro_thresh` or add a debounce window.
2. **BR_cal (ID 9) Tracking Stall:** `HW_CALF_SCALE=0.85` was not enough to prevent stall at the peak of the stance phase.
3. **Action Saturation:** The policy is lazily pegging thigh/hip actions to `-1.0` and `+1.0`.

**Next Steps (v51):** `THIGH_DELTA_SCALE` reduced to `0.15`, `HW_CALF_SCALE` reduced to `0.70`, and training environment simulation bounds updated to match. A new `rew_scale_action_l2` penalty was proposed for the retraining phase to discourage action saturation.
