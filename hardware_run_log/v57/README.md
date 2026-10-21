# v57 Hardware Run — Analysis
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.


**Date:** 2023-03-02  
**Log:** `pug_rl_20230302_210152.jsonl`  
**Model:** `policy.onnx` (Run 43 — hip-weighted penalty model)  
**Battery start:** 10.97 V  
**Command:** `vx=0.20 m/s`, `vy=0.0`, `yaw=0.0`  
**Outcome:** ❌ Worse than v56 — 7 recovery triggers in 34.6 s, heavy gyro noise, roll/pitch at tilt threshold on every trigger

---

## Run Statistics

| Metric | Value |
|---|---|
| Total logged steps | 1037 |
| Normal (action) steps | 900 (30.0 s) |
| Recovery clusters | **7** (steps 106, 227, 383, 591, 711, 795, 893) |
| Recovery steps total | 136 (13.1 % of run) |
| Mean cluster duration | ~19–21 steps (~650 ms each) |
| First recovery | Step 106 (3.5 s into run) |

---

## Root Cause: Gyro Spike Flood — Median Filter Bypassed or Insufficient

The most striking finding is the **gyro spike count**. Despite the 3-tap median filter added in v55:

| Axis | Mean | Max | Spikes > 5 rad/s |
|---|---|---|---|
| gyro_x | −0.397 | **127.98 rad/s** | **450 / 900 (50 %)** |
| gyro_y | −0.232 | **125.49 rad/s** | **473 / 900 (53 %)** |
| gyro_z | +3.784 | **101.37 rad/s** | **475 / 900 (53 %)** |

**Over 50 % of all steps contain a gyro spike exceeding 5 rad/s on every axis simultaneously.** The median filter is a 3-sample ring buffer; if spikes arrive on two consecutive steps, the filter's output contains the spike value rather than the clean one. At 13 % recovery overhead, the IMU interrupt rate or bus noise may have worsened relative to v56.

> **Key difference from v56:** In v56, spikes were occasional impulse events (single steps). Here they dominate the majority of steps, suggesting the filter window is too short OR the new model's servo current draws are causing more bus noise than the previous model.

---

## Recovery Trigger Analysis

Every recovery was preceded by large IMU tilt, not primarily by PWM desync — no servo exceeded the 150-count threshold during normal running:

| Before Step | Roll | Pitch | Max PWM Δ | LF Hip Sat | RF Hip Sat |
|---|---|---|---|---|---|
| 106 | −9.5° | **−19.6°** | 101 (S12) | 1.00 | 1.00 |
| 227 | **−19.7°** | −14.4° | 95 (S12) | 1.00 | 1.00 |
| 383 | −13.6° | +10.1° | 66 (S3) | 1.00 | 0.93 |
| 591 | −15.0° | **−20.3°** | 117 (S12) | 1.00 | 1.00 |
| 711 | **−23.2°** | −3.9° | 83 (S9) | 1.00 | 0.20 |
| 795 | −0.3° | **+24.4°** | 65 (S12) | 1.00 | 0.77 |
| 893 | **+26.3°** | −4.3° | 71 (S12) | 1.00 | 0.63 |

**Pattern:** LF hip action is saturated at |a|=1.0 on every single recovery trigger. The recovery gate is firing because of tilt (roll or pitch crossing the 30° = 0.523 rad threshold), not PWM desync — the gyro spikes are corrupting the IMU-derived tilt estimate, making the robot appear more tilted than it is, which triggers `_recovery_gate`.

Servo 12 (BL calf) shows the highest max PWM delta (121 counts, closest to threshold) on 10 normal steps — same persistent tracking issue as v55/v56.

---

## Action Statistics

| Metric | v56 | v57 | Δ |
|---|---|---|---|
| Mean saturation fraction | ~0.25 | **0.309** | ↑ worse |
| Steps ≥ 0.5 sat | ~18% | **23.9 %** | ↑ worse |
| Mean \|hip action\| | ~0.50 | **0.555** | ↑ worse |
| \|hip\| ≥ 0.9 fraction | ~20% | **24.1 %** | ↑ worse |
| Mean hip step-delta | ~0.65 | **0.760** | ↑ worse |
| Hip step-delta > 1.5 | ~50 | **85** | ↑ worse |
| Mean \|thigh action\| | ~0.55 | **0.685** | ↑ significantly worse |
| \|thigh\| ≥ 0.9 fraction | ~30% | **46.1 %** | ↑ significantly worse |

The hip-weighted L2 penalty (`w_hip = −0.25`) did **not** sufficiently reduce hip saturation — the thigh actions are unexpectedly worse, which is likely because with hips penalised, the policy shifted effort to the thigh dims which have a weaker L2 penalty (`w_th = −0.05`, 5× lighter).

---

## PWM Tracking

No servos exceeded the 150-count desync threshold during normal steps. Servo 9 (RB calf) continued its chronic tracking issue (mean Δ=37.6, 19 exceedances of 100 counts). Servo 12 (BL calf) also shows elevated tracking (mean Δ=26.3, 10 exceedances of 100 counts).

---

## Diagnosis Summary

| Issue | Severity | Evidence |
|---|---|---|
| Gyro spikes on 50%+ of steps | 🔴 Critical | 450–475 spikes > 5 rad/s per axis |
| Recovery from tilt (not desync) | 🔴 Critical | All 7 triggers show roll/pitch > 10° |
| LF hip saturated at every trigger | 🔴 High | hip[0]=1.00 at 6/7 triggers |
| Thigh saturation increase | 🟠 High | 46.1% steps with |thigh|≥0.9 (up from ~30%) |
| Servo 9 / 12 tracking | 🟡 Medium | Mean Δ 37.6 / 26.3 counts, no 150 crossings |

---

## Hypothesis: Why Worse Than v56?

1. **Gyro noise regression:** The 3-tap median filter is insufficient when spikes arrive on consecutive steps. The run shows spikes on ~50% of steps vs. occasional impulses in v55/v56, suggesting either (a) increased bus load from the new model's different gait pattern drawing more servo current, or (b) a systematic IMU configuration issue.

2. **Policy distributional mismatch:** The new model was trained with hip L2 + hip rate penalties. On hardware, without the obs_stats properly representing the actual gyro noise level, the angular velocity observations at inference are wildly out of distribution (spikes of 127 rad/s clipped to ±5 rad/s → always at clip). The policy then produces erratic hip reversals (step-delta max 2.57) trying to compensate for corrupted angular velocity observations.

3. **Tilt-triggered recovery masking desync:** With gyro noise corrupting pitch/roll estimates, the tilt gate fires before the PWM desync gate, making it impossible to assess if desync would have occurred.

---

## Next Steps

1. **Increase median filter window:** Expand from 3-sample to 5-sample median filter per gyro axis to handle consecutive-step spikes.
2. **Investigate IMU noise source:** Check if new model's different servo trajectory generates more PWM bus crosstalk. Compare bus idle current during v56 vs. v57 gait.
3. **Review obs_stats.npz match:** Confirm the obs_stats extracted from the new `policy.pt` correctly represent the training distribution, particularly gyro normalisation (`mean[6:9]`, `var[6:9]`).
4. **Thigh penalty increase:** If retraining, increase `w_th` from −0.05 to −0.15 to prevent thigh saturation compensating for hip penalties.
