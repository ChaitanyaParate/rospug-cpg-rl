# v59 Hardware Run — Analysis
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.


**Date:** 2023-03-02  
**Log:** `pug_rl_20230302_210227.jsonl`  
**Model:** Run 44 — diagonal asymmetry penalty (`rew_scale_action_diag_asym=-1.5`, replacing `rew_hip_asym`)  
**Battery start:** 11.46 V  
**Command:** `vx=0.20 m/s`, `vy=0.0`, `yaw=0.0`  
**Outcome:** ❌ **Worse than v57/v58** — 5 recovery clusters in 32.4s (12.8% recovery overhead), pitch-triggered. The diagonal asymmetry penalty failed: LF hip is still pegged at mean +0.875 (62.2% steps at full saturation).

---

## Run Statistics

| Metric | Value |
|---|---|
| Total logged steps | 768 |
| Normal (action) steps | 670 (22.3 s) |
| Recovery clusters | **5** (steps 178, 300, 397, 518, 664) |
| Recovery steps total | 98 (12.8 % of run) |
| Run duration | 32.4 s |
| Battery start | 11.46 V |

---

## Root Cause: LF Hip Still Saturated — Diagonal Penalty Insufficient

The new `rew_action_diag_asym` term (replacing `rew_hip_asym`) was intended to enforce symmetry between diagonal trot pairs (LF↔RB, LB↔RF). It has **not** resolved the issue:

### Action Saturation Statistics (normal steps)

| Dim | Joint | Mean | Max|Abs | ≥0.9 sat | =1.0 sat |
|---|---|---|---|---|---|
| 0 | thigh_lf | −0.123 | 1.000 | **54.0%** | **45.5%** |
| 1 | thigh_lb | +0.002 | 1.000 | 48.1% | 43.1% |
| 2 | thigh_rf | −0.410 | 1.000 | 45.5% | 41.9% |
| 3 | thigh_rb | −0.117 | 1.000 | 17.3% | 11.5% |
| 4 | **hip_lf** | **+0.875** | 1.000 | **69.9%** | **62.2%** |
| 5 | hip_lb | −0.005 | 0.790 | 0.0% | 0.0% |
| 6 | hip_rf | +0.492 | 1.000 | 28.1% | 20.3% |
| 7 | hip_rb | −0.037 | 0.790 | 0.0% | 0.0% |

**Key finding:** `hip_lf` (dim 4) has mean +0.875 and is at full saturation 62.2% of the time. This is **worse than v57** (mean +0.555). The policy has deeply locked the LF hip as a persistent exploit and no reward penalty applied so far has been strong enough to break it.

### Diagonal Pair Asymmetry

| Pair | Joint group | Mean |Δ| |
|---|---|---|
| LF ↔ RB | Thigh | **0.962** |
| LB ↔ RF | Thigh | 0.746 |
| LF ↔ RB | Hip | **0.920** |
| LB ↔ RF | Hip | 0.734 |
| **Total diagonal mismatch** | — | **3.362** |

A symmetric trot would yield ~0.0 on all diagonal deltas. Mean total mismatch of 3.36 (out of a theoretical max of 8.0) indicates the policy is operating in a fundamentally asymmetric regime. The `rew_action_diag_asym` term is firing heavily but the policy still finds it cheaper to tolerate the penalty than to abandon the LF hip exploit.

---

## Gyro Spike Analysis

The 5-tap median filter (upgraded from 3-tap after v57) appears to have **not improved** gyro noise:

| Axis | Mean | Max | Spikes >5 rad/s |
|---|---|---|---|
| gyro_x | −0.062 | **127.98 rad/s** | **365 / 670 (54.5%)** |
| gyro_y | −0.485 | **127.99 rad/s** | **375 / 670 (56.0%)** |
| gyro_z | +3.141 | **85.48 rad/s** | **342 / 670 (51.0%)** |

Spike prevalence is essentially unchanged from v57 (50–53% per axis). The 5-tap filter window increase has had negligible effect. The dominant gyro_z mean of **+3.14 rad/s** indicates a persistent clockwise yaw bias in the corrupted observations — the policy likely applies persistent LF hip +1.0 to "counter-rotate" leftward.

---

## Recovery Trigger Analysis

All 5 recoveries were pitch-triggered (not PWM desync):

| Before Step | Roll (°) | Pitch (°) | gyro_z (rad/s) |
|---|---|---|---|
| 178 | −12.87 | **−17.79** | 27.41 |
| 300 | −15.89 | **−11.83** | 31.64 |
| 397 | −14.97 | **−21.74** | 37.60 |
| 518 | −7.93 | **−19.15** | 10.04 |
| 664 | −6.10 | **−17.41** | 11.48 |

Pitch consistently exceeds −10° before every trigger (nose-diving). The high gyro_z from spikes corrupts the apparent rotation estimate.

---

## PWM Tracking Analysis

| Servo | Mean |Δ| | Max |Δ| | >100 counts |
|---|---|---|---|
| S3 (LF calf) | 21.2 | 68 | 0 (0.0%) |
| S6 (LB calf) | 19.2 | 58 | 0 (0.0%) |
| **S9 (RF calf)** | **39.0** | **106** | **9 (1.3%)** |
| S12 (RB calf) | 24.7 | 107 | 5 (0.7%) |
| S2 (LF thigh) | 17.7 | 63 | 0 (0.0%) |
| S5 (LB thigh) | 12.4 | 55 | 0 (0.0%) |
| S8 (RF thigh) | 20.3 | 106 | 2 (0.3%) |
| S11 (RB thigh) | 21.4 | 85 | 0 (0.0%) |
| S1–S4 (hips) | 6–17 | ≤74 | 0 (0.0%) |

S9 (RF calf) remains the worst tracking servo (mean Δ=39.0, same chronic lag as v57). No servo crossed the 150-count desync threshold.

---

## Left-Right Hip Asymmetry

| Metric | Value |
|---|---|
| Mean left hip (LF+LB avg) | **+0.435** |
| Mean right hip (RF+RB avg) | **+0.228** |
| Mean |L−R| | 0.360 |
| Max |L−R| | 0.919 |

The asymmetry is driven exclusively by LF hip (dim 4, mean +0.875). LB hip (dim 5, mean −0.005) is near zero.

---

## Diagnosis Summary

| Issue | Severity | Evidence |
|---|---|---|
| LF hip permanently saturated at +1.0 | 🔴 Critical | 62.2% steps at full sat, mean +0.875 |
| Diagonal action asymmetry | 🔴 Critical | Mean total mismatch 3.36/8.0 |
| Gyro spikes on ~50% of steps | 🔴 Critical | 5-tap filter ineffective vs. v57 |
| Pitch-triggered recoveries (nose-dive) | 🔴 High | Pitch ≤ −12° before all 5 triggers |
| S9 (RF calf) tracking lag | 🟡 Medium | Mean Δ=39.0, 9 exceedances of 100 counts |

---

## Why The Diagonal Penalty Failed

1. **The LF hip exploit is a yaw-compensation bias, not a gait asymmetry.** The gyro_z mean of +3.14 rad/s (from IMU corruption) tells the policy it is constantly spinning clockwise. Applying LF hip +1.0 is the policy's learned response to "counter-rotate" leftward. No diagonal or symmetry penalty can fix a corrupted observation driving a persistent, rational in-distribution response.

2. **The penalty is insufficient relative to the velocity reward.** At mean diagonal mismatch = 3.36 and `w=-1.5`, the penalty is ~−5.0/step. The velocity reward at vx=0.20 is ~+3.0/step. The policy remains net positive despite the penalty because the LF hip exploitation maintains balance enough to keep the velocity reward alive.

---

## Next Steps (Priority Order)

1. **Fix the IMU corruption first.** Three successive penalty increases (v55→v57→v59) have all failed to dislodge the LF hip exploit. The exploit is a rational response to corrupted input, not a reward misspecification. Increasing penalties further will not help.
2. **Isolate the gyro spike source.** Likely STM32 serial bus crosstalk from servo PWM — switching to a separate I2C/SPI IMU read path or adding hardware RC filtering is the correct fix.
3. **Retrain after hardware fix.** A policy trained on clean sim observations will always be maximally out-of-distribution when the deployment gyro is a spike-dominated signal.
