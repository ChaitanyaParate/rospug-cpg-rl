# v73 Hardware Run Analysis
**File:** `pug_rl_20230302_210138.jsonl`  
**Duration:** 29.5 seconds (EXTREMELY SHORT — run terminated)  
**Verdict:** 🔴 **Catastrophic Failure — Policy incompatible with hardware**

---

## TL;DR — Root Cause

> The v73 run used the **new 16-dim ONNX policy** (trained with the 16-dim PMTG + thigh_offset architecture), but the policy's **reward landscape had not yet converged** to a stable gait. The robot displayed **extreme instability** from step 2 and suffered **3 full recovery bouts in 29.5 seconds** — a recovery rate 7× worse than v71.
>
> The biggest smoking gun is **extreme action saturation on the thigh_offset dimensions**: the LB and RB offsets are biased at **−0.23 and −0.25 rad** (nearly −15°) for the entire run, pushing the rear legs permanently backward. Combined with very low thigh amplitude on the LF leg (pinned at minimum 63% of the time), the robot had no stable stance from the first second.

---

## Run Overview

| Metric | v73 | v71 (best) | Change |
|---|---|---|---|
| Duration | **29.5s** | 88.5s | **−67%** |
| Recovery bouts | **3** | 7 | 3× worse rate (3 in 29s vs 7 in 88s) |
| Mean recovery interval | **~9.2s** | ~11.7s | −21% |
| Roll std | **8.61°** | ~4.2° | **+105%** |
| Pitch std | **9.67°** | ~5.1° | **+90%** |
| Gyro mean magnitude | **25.81 rad/s** | ~8.5 rad/s | **+204%** |
| Gyro max | **164.7 rad/s** | ~65 rad/s | **+153%** |
| Action saturation frac | **50.3%** | ~30% | **+68%** |

---

## 1. Timeline of Instability

The robot was never stable. Tilt events began almost immediately at step 2 (t=0.19s):

| Time | Event |
|---|---|
| t=0–2.2s | Warm-up ramp; massive gyro spikes from step 2 |
| t=2.2s | First large pitch event (−20°) at step 42 |
| t=3.4–3.8s | Roll exceeds +39° (fall risk), pitch +30° simultaneously |
| **t=7.0–8.0s** | **Recovery Bout 1** — roll peak 35.8°, pitch peak 30.1° (1.0s) |
| t=10–14s | Continued instability, roll/pitch oscillating ±20°+ |
| **t=17.9–19.0s** | **Recovery Bout 2** — pitch peaks at 42.8° (1.1s) |
| t=20–26s | Chronic instability: 33+ tilt events >20° in 6 seconds |
| **t=27.0–28.0s** | **Recovery Bout 3** — pitch peak 35.5° (1.0s) |
| t=28.1s onward | `cmd_hw = 0` for all joints — robot stopped |

---

## 2. The Thigh Offset Problem (Root Cause #1)

The new 16-dim policy outputs `raw[12:16]` as thigh offset values, decoded as:
`thigh_offset = tanh(raw[12:16]) * 0.35`

**The decoded offsets were severely biased throughout the entire run:**

| Leg | Mean Offset | Std | Effect |
|---|---|---|---|
| LF | −0.061 rad (−3.5°) | 0.180 | Mild backward lean |
| **LB** | **−0.231 rad (−13.2°)** | 0.069 | **Rear-left pushed permanently backward** |
| RF | −0.033 rad (−1.9°) | 0.176 | Negligible |
| **RB** | **−0.255 rad (−14.6°)** | 0.044 | **Rear-right pushed permanently backward** |

The rear legs (LB and RB) were pushed **~14° backward** on average for the entire run. This means:
- The rear of the robot was in a constant "crouched backward" stance
- The front legs had no matching offset, creating a permanent **nose-down pitch bias**
- The bias was fighting the CPG gait cycle, causing chaotic oscillation

This is not a hardware bug — it is the policy having learned a bad initialization distribution for the new 16-dim action space.

---

## 3. Thigh Amplitude Saturation (Root Cause #2)

**Thigh amplitude by leg:**

| Leg | Mean | % Time at Minimum (0.138 rad) |
|---|---|---|
| **LF** | 0.153 rad | **63% of the run** |
| LB | 0.176 rad | 23% |
| RF | 0.206 rad | 5% |
| RB | 0.243 rad | 2% |

The **LF thigh is pinned at the minimum amplitude (0.138 rad) for 63% of the run.** The front-left leg is barely lifting off the ground. Only 3 legs are walking with reasonable amplitude while LF shuffles.

**Calf amplitude by leg:**

| Leg | Mean | % at Min (0.467) | % at Max (0.583) |
|---|---|---|---|
| **LF** | 0.492 | **56%** | 5% |
| **LB** | 0.567 | 2% | **69%** |
| RF | 0.504 | 45% | 11% |
| **RB** | 0.485 | **66%** | 3% |

LB calf is maxed out at 0.583 (69% of steps) while LF/RB calves are pinned at minimum. This is a **diagonal asymmetric gait** (LB vs LF/RF/RB) — exactly the failure mode when symmetry penalties are insufficient.

---

## 4. Action Saturation

| Metric | Value |
|---|---|
| Mean saturation fraction | **50.3%** |
| Steps with >50% dims saturated | 38.8% |
| Max saturation in one step | **87.5%** (14/16 dims at clip limit) |

The policy is pushing 7–14 out of 16 action dimensions to their hard clip limits (`±0.4`). **A well-trained policy should almost never hit hard clips.** This level of saturation indicates the network has not learned a smooth control manifold and is banging against constraints.

---

## 5. First Half vs Second Half Comparison

| Metric | H1 (0–13.7s) | H2 (13.8s+) | Trend |
|---|---|---|---|
| Roll std | 8.03° | **9.03°** | ↑ Degrading |
| Pitch std | 8.40° | **10.33°** | ↑ Degrading |
| Gyro mean | 21.47 rad/s | **30.73 rad/s** | ↑ **+43%** worse |
| Gyro max | 115.7 rad/s | 126.8 rad/s | ↑ Worse |

Unlike v71, where stability improved in the second half (VE kicking in, policy warming up), **v73 deteriorates**. The bad offsets cause bad stances → falls → recovery → re-entry with saturated actions → worse stances.

---

## 6. Recovery Mode Analysis

| Bout | Time | Duration | Roll Peak | Pitch Peak | Pre-entry Gyro |
|---|---|---|---|---|---|
| 1 | t=7.0–8.0s | 1.0s | **35.8°** | 30.1° | 73 rad/s |
| 2 | t=17.9–19.0s | 1.1s | 18.5° | **42.8°** | 75 rad/s |
| 3 | t=27.0–28.0s | 1.0s | 18.7° | 35.5° | 78 rad/s |

All 3 recovery events were preceded by **gyro magnitudes of 73–78 rad/s** — roughly 3× the threshold seen before recoveries in v71. The policy creates instability so fast that the gyro saturates before the recovery gate can engage.

---

## 7. Root Cause Summary

| # | Root Cause | Evidence | Severity |
|---|---|---|---|
| 1 | **LB+RB thigh offsets chronically −14°** — rear legs pushed backward | raw[12:16] LB mean=−0.231 rad, RB mean=−0.255 rad | 🔴 Critical |
| 2 | **LF thigh amplitude at minimum 63% of time** — front-left barely walking | thigh_amp[LF] at 0.138 rad for 63% of steps | 🔴 Critical |
| 3 | **Extreme action saturation (50.3% mean)** — policy banging against bounds | saturation_frac mean=0.503, max=0.875 | 🟠 High |
| 4 | **Gyro 3× worse than v71** — policy instability causes mechanical chaos | gyro_mean 25.8 vs 8.5 rad/s | 🟠 High |
| 5 | **Degrading trend** — instability compounds in second half | gyro_mean: 21.5 → 30.7 rad/s (+43%) | 🟡 Medium |
| 6 | **`thigh_offset` not separately logged** | offset extracted indirectly from raw[12:16] | 🟡 Medium |

---

## 8. Comparison to Previous Runs

| Run | Duration | Recoveries | Roll Std | Pitch Std | Gyro Mean |
|---|---|---|---|---|---|
| v71 (12-dim, best ever) | 88.5s | 7 | ~4.2° | ~5.1° | ~8.5 rad/s |
| **v73 (16-dim, new policy)** | **29.5s** | **3** | **8.61°** | **9.67°** | **25.8 rad/s** |

v73 is the worst run in the 16-dim era, representing the **initial untrained phase** of the new architecture.

---

## 9. What Needs to Happen

1. **Keep training longer.** The 16-dim policy is undertrained. The offset dimensions have not learned a symmetric balanced equilibrium. This is expected at the start of a new architecture.

2. **Add offset magnitude penalty in training rewards:**
   ```python
   # Penalize large thigh offsets to prevent LB/RB backward bias
   reward -= 0.01 * torch.sum(thigh_offset ** 2, dim=-1)
   ```

3. **Add `thigh_offset` to telemetry logging** in `pug_rl_node.py`:
   ```python
   "action": {
       "thigh_amp": [...],
       "hip_signed": [...],
       "calf_amp": [...],
       "thigh_offset": [...],   # ← ADD THIS
       "saturation_frac": ...
   }
   ```

4. **Consider reducing `pmtg_thigh_offset_max` from 0.35 to 0.175 rad (10°)** during early training to prevent large offset exploration before the policy learns symmetric gaits.

5. **Do NOT run hardware again until training rewards plateau** and policy shows symmetric amplitude and offset distributions in simulation.
