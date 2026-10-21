# v49 — Run 36 Policy (Anti-Spin Retrain, DR Stage 0)
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.


**Log:** `pug_rl_20230302_210522.jsonl`  
**Date:** 2026-09-07  
**Policy:** `2026-09-03_15-24-57` checkpoint `model_3500.pt`  
**Mode:** RL closed-loop (`open_loop: false`)  
**Command target:** `vx=0.2, vy=0.0, yaw=0.0`  
**Scales:** `THIGH_DELTA_SCALE=0.15`, `HIP_DELTA_SCALE=0.20`

---

## Run Summary

| Metric | Value |
|---|---|
| Total control steps | 1,150 |
| Wall duration | 55.1 s |
| Commanded ctrl_hz | 30 Hz |
| Achieved ctrl rate | **~20.9 Hz** (median step gap: 40ms) |
| Recovery gate activations | **193 steps / 10 episodes** ⚠️ |
| Falls | 0 (robot upright throughout) |
| Max \|roll\| | 49.4° (IMU spike during bus chatter, not a real tilt) |
| Max \|pitch\| | 50.5° (same) |

> ⚠️ **Recovery gate fired 10 times (193 steps, 14.4% of run).** Each episode was triggered by gyro saturation from STM32 bus-chatter vibration (peak gyro: ±128 rad/s), **not a real fall** — immediately after each episode the robot's roll/pitch returned to ~1° confirming the chassis remained upright throughout. This is the known bus-vibration-induced gyro spike artifact first documented in v28.

---

## Action Saturation

The policy saturated at full output more often than ideal, but significantly better than v47/v48:

| Saturation Band | Steps | % |
|---|---|---|
| 0–20% | 49 | 4.3% |
| 20–40% | 367 | 31.9% |
| 40–60% | 236 | 20.5% |
| 60–80% | 397 | 34.5% |
| 80–100% | 101 | 8.8% |

- **63.8% of steps** had saturation ≥ 0.5 (policy near the edge of its action range)
- Only **0.3% fully saturated** at all 8 dims simultaneously — much better than v47 (54.8% constant `(1,-1,-1,1)` pattern)

### Hip Action Pattern
The anti-spin retrain (`rew_scale_yaw_drift = -30.0`) successfully broke the previous exploit.
- **v47/v48 pattern:** `(1.0, -1.0, -1.0, 1.0)` dominated >54% of steps (pure spin)
- **v49 pattern:** `(1.0, -1.0, -1.0, 1.0)` only 3.7% of steps — no longer dominant
- LF hip no longer locked at -1.0 (only 1.5% saturation vs 49.5% before)
- RF hip: 54.1% saturated at -1.0 (residual bias, but opposite to v47)

Mean delta_hip `[lf, lb, rf, rb]`: `[+0.572, -0.546, -0.623, +0.685]` — near-symmetric push forward/back.

---

## Per-Servo PWM Analysis

| ID | Name | Cmd Mean | Cmd Range | Act Mean | Act Range | Mean |Δ| | Max |Δ| | Lag >5° (%) |
|---|---|---|---|---|---|---|---|---|
| 1  | FR_hip | 497.8 | [440, 575] | 491.7 | [466, 512] | 12.8 | 102 | 9.6% |
| 2  | FR_thi | 295.1 | [235, 352] | 292.5 | [239, 317] | 18.1 | 109 | 24.8% |
| 3  | FR_cal | 503.4 | [446, 534] | 497.3 | [457, 523] | 18.0 | 63  | 22.3% |
| 4  | FL_hip | 502.2 | [419, 550] | 504.2 | [459, 541] | 17.4 | 103 | 20.3% |
| 5  | FL_thi | 701.4 | [648, 757] | 701.1 | [671, 738] | **8.7**  | 74  | **7.3%** |
| 6  | FL_cal | 496.4 | [465, 554] | 501.0 | [471, 541] | 18.7 | 76  | 22.9% |
| 7  | BR_hip | 502.2 | [423, 550] | 501.4 | [468, 540] | 14.8 | 79  | 15.1% |
| 8  | BR_thi | 299.3 | [262, 318] | 299.3 | [274, 312] | **2.3**  | 33  | **0.1%** |
| 9  | BR_cal | 497.8 | [388, 537] | 485.7 | [410, 534] | **35.2** | 126 | **42.3%** ⚠️ |
| 10 | BL_hip | 498.2 | [465, 572] | 493.1 | [463, 520] | 15.2 | 105 | 18.1% |
| 11 | BL_thi | 700.3 | [640, 763] | 695.3 | [647, 743] | 15.9 | 116 | 16.8% |
| 12 | BL_cal | 500.9 | [460, 606] | 499.4 | [459, 566] | 26.6 | 147 | **32.1%** ⚠️ |

### ⚠️ Problem Servos
- **ID 9 (BR_cal):** Worst tracking. 42.3% of steps lag > 5°. 24 stall events (max 12 consecutive). Rear-right calf is consistently failing to reach commanded position.
- **ID 12 (BL_cal):** 32.1% lag, 11 stall events. Max delta 147 PWM (~26°). Rear-left calf also struggling.
- **ID 2 (FR_thi) / ID 11 (BL_thi):** Moderate lag (24.8% and 16.8%), isolated stall events.
- **ID 8 (BR_thi):** Best tracked servo — 0.1% lag, near-zero stall.

### Servo Stall Summary
| ID | Name | Stall Events | Max Run |
|---|---|---|---|
| 9 | BR_cal | 24 | 12 steps |
| 12 | BL_cal | 11 | 12 steps |
| 11 | BL_thi | 2 | 5 steps |
| 4 | FL_hip | 1 | 4 steps |
| 2 | FR_thi | 1 | 3 steps |

> The rear calf servos (IDs 9 and 12) are the primary tracking bottleneck. The large commanded angle range for rear calves combined with the bus throughput ceiling is causing persistent stall events.

---

## IMU Stability

| Segment | Roll Mean | Max |Roll| | Pitch Mean | Max |Pitch| |
|---|---|---|---|---|
| First 383 steps | -0.5° | 35.4° | -1.4° | 39.3° |
| Mid 383 steps | -0.6° | 48.2° | -1.7° | 39.2° |
| Last 383 steps | -0.9° | 49.4° | -2.2° | 37.1° |

- Mean tilt is stable and close to zero throughout (mean roll ≈ −0.7°, mean pitch ≈ −1.8°)
- Large peak tilts (up to ±49°/±50°) are **gyro-spike artifacts from bus chatter** — not real chassis tilts. The raw IMU roll/pitch (complementary filter output) returns to ~1° within 2 steps after each recovery episode ends.
- The gyro at recovery onset was pegged at **±127.98 rad/s** (hardware saturation) in every episode — confirming the trigger is electrical noise, not mechanical instability.

---

## Velocity Tracking

- `vel_est_x`: mean = **+0.166 m/s** (target = 0.20 m/s, 83% tracking efficiency)
- `vel_est_y`: mean = +0.000 m/s ✅ (no lateral drift)

---

## Control Loop Timing

- Target: 33.3 ms (30 Hz)
- Median interval: **40.0 ms** (~25 Hz achieved)
- Mean interval: 47.9 ms (~20.9 Hz)
- Steps > 40 ms: **52.2%** — consistent ~25 Hz operation
- Steps > 100 ms: 2.0% (large stalls from servo bus blocking)

The 25 Hz achieved rate vs 30 Hz target is the bus throughput ceiling effect documented since v45.

---

## Conclusions

### ✅ What Worked
1. **Anti-spin retrain succeeded** — `rew_scale_yaw_drift=-30.0` eliminated the spinning exploit
2. **55 seconds of continuous walking** — longest RL deployment yet
3. **Velocity roughly tracked** — 83% of target vx achieved
4. **Symmetrical hip actions** — policy learned near-symmetric forward gait
5. **No real falls** — chassis remained upright for the entire 55 s run

### ⚠️ Issues to Investigate
1. **Recovery gate firing on bus-chatter gyro spikes** — 10 episodes, 193 steps (14.4% of run). The gate uses raw gyro (not clamped), and the STM32 bus vibration saturates the gyro to ±128 rad/s on stance transitions. The gate fired correctly per its design, but is responding to electrical noise rather than actual instability. Mitigation: raise `recovery_gyro_thresh` or add a debounce window before classifying as a fall.
2. **BR_cal (ID 9) and BL_cal (ID 12) persistent stall** — rear calf servos cannot reliably follow commanded positions. Root cause: combination of large calf amplitude (BACK_CALF_AMP) and the 25 Hz actual bus rate. Consider reducing `BACK_CALF_AMP` or slowing rear calf trajectories.
3. **63.8% saturation > 0.5** — policy still operating at high authority. More training time or reduced THIGH/HIP_DELTA_SCALE may help.
4. **25 Hz actual vs 30 Hz commanded** — inherent bus throughput ceiling. Not a software bug.
