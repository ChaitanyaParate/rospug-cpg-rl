# v74 Hardware Run — Deep Analysis

**Log:** `hardware_run_log/v74/pug_rl_20230302_210252.jsonl`  
**Model:** `model_10000.pt` | **Duration:** 31.87s | **Steps:** 509 | **Ctrl Hz:** 20 Hz | **Battery start:** 12,095 mV  
**Recovery triggers:** 3 episodes (t=8.17s, t=17.57s, t=29.03s) | **Verdict:** Catastrophic sim-to-real gap — policy is well-trained but does not transfer

---

## Executive Summary

> [!CAUTION]
> **This is model_10000.pt on hardware.** The sim eval of the exact same checkpoint shows near-perfect gait (roll std=0.18°, pitch std=0.07°). On hardware, the identical policy produces roll std=7.9° and 3 fall events. The problem is **not undertraining** — it is a **catastrophic sim-to-real (sim2real) gap**.

| Metric | SIM (model_10000) | HARDWARE v74 | Ratio |
|--------|------------------|-------------|-------|
| Roll std | 0.18° | **7.9°** | 44× worse |
| Pitch std | 0.07° | **9.3°** | 133× worse |
| vx std | 0.030 | **0.214** | 7× worse |
| Max |roll| | 7.6° | **41.8°** | 5.5× worse |
| Recovery events | 0 | **3** | — |

The policy has learned a correct gait in simulation. The failure mode is the physical world presenting observations the policy has never seen during training.

---

## 1. Saturation — Still Very High, Slightly Improved

| Metric | v71 (best) | v73 (bad) | v74 (this run) |
|--------|-----------|----------|----------------|
| Mean saturation fraction | ~0.25 | ~0.50 | **0.464** |
| Steps with sat > 50% | ~5% | high | 25.0% |
| Steps with sat > 75% | ~0% | high | 0.2% |

At 46% average saturation, 7.4 of 16 action dimensions are pushed against their physical limits on every single step. The policy is not modulating — it is **banging against constraints**. This means the policy's internal Q-value landscape is still dominated by reward noise, not a coherent locomotion strategy.

> **Slight improvement over v73:** The very-high-saturation tail (>75%) nearly vanished. The policy is no longer fully lost — it has found a *partial* solution, but it's not yet robust.

---

## 2. Per-Dimension Action Saturation — The Critical Diagnosis

This is the most important section. Each of the 16 action dims tells a story:

| Dim | Label | Mean | Sat+ | Sat- | Total Sat | Interpretation |
|-----|-------|------|------|------|-----------|----------------|
| 0 | thigh_amp_LF | -0.761 | 0% | **56.6%** | 56.6% | 🔴 LF leg is stuck at minimum stride height |
| 1 | thigh_amp_LB | -0.124 | 3% | 5% | 7.9% | ✅ Healthy |
| 2 | thigh_amp_RF | -0.149 | 2% | 8% | 10.4% | ✅ Healthy |
| 3 | thigh_amp_RB | +0.717 | **50.5%** | 0% | 50.5% | 🟡 RB uses maximum stride height |
| 4 | hip_LF | +0.273 | 1% | 0% | 1.2% | ✅ Healthy |
| 5 | hip_LB | +0.015 | 0% | 1% | 0.8% | ✅ Healthy |
| 6 | hip_RF | -0.134 | 0% | 0% | 0% | ✅ Healthy |
| 7 | hip_RB | +0.155 | 0% | 0% | 0% | ✅ Healthy |
| 8 | calf_LF | -0.039 | 20% | 26% | **45.2%** | 🟡 Calf uncertain, oscillating |
| 9 | calf_LB | +0.396 | 46% | 8% | **54.2%** | 🟡 LB calf near max |
| 10 | calf_RF | -0.389 | 13% | 47% | **59.3%** | 🔴 RF calf oscillating near min |
| 11 | calf_RB | -0.403 | 9% | 46% | **55.6%** | 🔴 RB calf near min |
| 12 | offset_LF | -0.222 | 5% | 12% | 17.3% | 🟡 LF lean slightly backward |
| 13 | offset_LB | -0.781 | 0% | **41.5%** | 41.5% | 🔴 LB severely backward biased |
| 14 | offset_RF | +0.230 | 12% | 1% | 13.6% | 🟡 RF lean slightly forward |
| 15 | offset_RB | **-0.936** | 0% | **84.3%** | **84.3%** | 🔴🔴 RB almost always at maximum backward |

**Most damning findings:**
- **Dim 0 (LF thigh_amp):** Mean of -0.761 means the LF leg is chronically at minimum stride height. This leg is barely lifting. It is being dragged.
- **Dim 15 (RB thigh_offset):** Mean of -0.936 (84% saturated negative). The RB leg is permanently tilted 14.5° backward. This creates massive front/back center-of-mass asymmetry.
- **Calf dims 8/9/10/11:** All four calf dimensions are heavily saturated in contradictory directions — this tells us the policy is still figuring out the swing/stance mapping and doesn't have a consistent answer.

---

## 3. Thigh Offset — The Rear-Leg Backward Bias Persists

This was the v73 kill factor and it is still present, though it has changed character:

| Leg | Mean Offset | Degrees | Pegged at -max | Diagnosis |
|-----|------------|---------|----------------|-----------|
| LF | -0.065 rad | -3.7° | 15.9% | Slight backward lean |
| LB | -0.219 rad | **-12.5°** | 52.1% | 🔴 Severely backward, half the time maxed |
| RF | +0.065 rad | +3.7° | pegged+: 15.3% | Slight forward lean |
| RB | -0.252 rad | **-14.5°** | **87.8%** | 🔴🔴 Almost permanently at max backward |

**Diagonal imbalance:** The RB and LB (both rear legs) are biased strongly backward. The sum of the LF+RB trot-pair offsets is **-0.317 rad** — nearly a full diagonal tilted backward. A balanced gait would have this near zero. The LB+RF diagonal is also unbalanced at -0.153 rad.

This backward bias pushes the robot's center of mass rearward, causing it to pitch backward and stumble over its own rear legs. The rear legs scrape the ground throughout their swing phase.

---

## 4. Thigh Amplitude — LF Leg Paralysis

| Leg | Mean Amp | Min-Pinned % | Assessment |
|-----|----------|-------------|------------|
| LF | **0.154 rad** | **55.6%** | 🔴 Nearly half the time at minimum (0.138) |
| LB | 0.196 rad | 4.1% | ✅ Reasonable |
| RF | 0.195 rad | 7.3% | ✅ Reasonable |
| RB | **0.254 rad** | 0% | Max stride height |

The LF leg stride amplitude is 40% smaller than RB. The robot is limping — the front-left leg barely clears the ground while the rear-right leg takes huge strides. This diagonal mismatch (LF min-amp + RB max-amp) creates a rocking motion rather than a smooth trot.

---

## 5. IMU Stability — Chaotic But Not Catastrophic

| Metric | Value | Assessment |
|--------|-------|-----------|
| Roll std | 7.9° | 🔴 Very high (v71 baseline ~3°) |
| Pitch std | 9.3° | 🔴 Very high |
| Roll range | -41° to +42° | 🔴 Near recovery threshold (±40°) |
| Pitch range | -37° to +30° | 🔴 Near threshold |
| Steps |roll|>15° | 27 (5.3%) | Recovering but barely |
| Steps |pitch|>20° | 29 (5.7%) | High oscillation |

The IMU swings to within 1° of the 40° roll recovery threshold. **Recovery mode was triggered 3 times** (at t=8.17s, 17.57s, and 29.03s), constituting 69 recovery-mode rows. Episode 1 (roll=43.7°) was a clear fall. After each episode the robot restabilised, which is why the run persisted for 31.9s total.

---

## 6. Velocity Tracking — Surprisingly Not Bad

| Metric | Value |
|--------|-------|
| cmd_vx mean | 0.180 m/s |
| vel_est vx mean | 0.263 m/s |
| Tracking error mean | +0.083 m/s (overshooting) |
| Steps vx < 0 (backward) | 33 (6.5%) |
| Steps vx > 0.15 (forward) | **393 (77.2%)** |

Despite the terrible posture and high saturation, the robot was mostly moving forward for 77% of the run. This is actually meaningful signal: **the policy has learned forward locomotion direction, but not stable posture**. This suggests the instability is pure undertrained saturation, not a fundamental logical error.

---

## 7. Timing / Latency Issues

There are **40 steps with step_gap > 50ms** (ideal is <5ms for 20Hz). Two extreme spikes stand out:
- **step 90, t=5.27s: gap=296ms** — 6 missed control cycles
- **step 180, t=11.03s: gap=294ms** — another 6 missed cycles

These ~300ms blackouts likely correspond to the worst wobble events visible in physical hardware. They could be caused by ROS scheduling jitter, serial bus stalls, or the robot nearly falling and the control loop pausing. These are dangerous at 20Hz control.

---

## 8. PWM Servo Travel — Healthy Range

| Servo | Joint | Span (PWM) | Assessment |
|-------|-------|-----------|------------|
| S2 | lf_thigh | 147 | ✅ Wide range |
| S5 | lb_thigh | 161 | ✅ Wide range |
| S8 | rf_thigh | 143 | ✅ Wide range |
| S11 | rb_thigh | 106 | 🟡 Slightly restricted (offset-biased) |
| S1 | lf_calf | 86 | ✅ |
| S3 | lf_hip | 92 | ✅ |

The thigh servos are getting good travel range — they are not mechanically stuck. The asymmetries seen above are purely software/policy-driven.

---

## 9. Root Cause — Why Is This Happening?

The data tells a coherent story:

```
Policy is undertrained
    ↓
Gradient signal is still dominated by reward noise
    ↓
Policy finds partial signal: "move forward" → vx tracking improves
    ↓
But it hasn't learned: "balance LF/RB amplitude" or "keep offsets symmetric"
    ↓
LF gets assigned min amplitude (policy learned: don't use this leg, RB does the work)
    ↓
RB gets assigned max backward offset (policy learned: tilt back = more forward thrust)
    ↓
This creates diagonal instability (LF/RB mismatch) + rear-heavy CoM → pitching
    ↓
Robot oscillates wildly but doesn't fall because the raw locomotion signal is present
```

This is a classic **premature convergence to a local minimum** in a multi-dimensional action space. The policy found one mode (forward motion) but didn't find the other (balance). It needs many more training iterations to learn that symmetric gaits are also more energy-efficient.

---

## 10. Comparison to v73

| Metric | v73 | v74 | Trend |
|--------|-----|-----|-------|
| Duration | 29.5s | 31.9s | +8% ✅ |
| Mean saturation | ~0.50 | 0.464 | -7% ✅ |
| Sat >75% steps | high | 0.2% | ✅ Major improvement |
| LF thigh_amp pinned | ~63% | 55.6% | Slight improvement |
| RB offset pegged -max | very high | 87.4% | Still critical 🔴 |
| LB offset pegged -max | unknown | 52.1% | 🔴 |
| Roll std | very high | 7.9° | Slightly better |
| Forward motion (vx>0.15) | unknown | 77% | Good signal ✅ |

The trend is in the right direction but the core failure modes (LF paralysis + rear-leg backward bias) are persistent and deeply embedded in the policy.

---

## 11. Root Cause: Sim-to-Real Gap

This is the most important finding. The policy is **correctly trained** (sim is near-perfect) but the sim does not faithfully model hardware. Three specific failure modes:

### 11a. Velocity Estimator (VE) Corruption

VE outputs physically impossible values during startup:

| VE output | Sim (grounded) | Hardware actual |
|-----------|---------------|-----------------|
| vz | ~0 m/s | **max 3.006 m/s**, std=0.500 |
| vy | ~0 m/s | **max 1.922 m/s**, 3.7% >0.5 m/s |

During prepos phase (steps 1-54, joint pos=0), VE receives gyro/accel from a robot settling onto the ground:
- step 4: vz = **+2.006 m/s**
- step 6: vy = **+1.922 m/s**, vz = **+3.006 m/s**

Since  occupies the **first 3 dims** of the 60-dim obs vector, this corruption is the first thing the policy sees at startup. The policy was never trained on  — this drives it into an unseen state immediately.

### 11b. Joint Feedback Dropout

**54 steps (10.6%)** have all joint positions = 0. Servo feedback hasn't initialised during prepos/rampup. The policy sees zeros for ~2.7s, then positions suddenly appear — a distributional shift absent in sim.

### 11c. Gyro Noise Spikes

Hardware gyro reaches **124.3 deg/s** peak, 13.4% of steps above 50 deg/s. Corrupts  obs dims 3-5.

### 11d. The Causal Chain



---

## 12. What Needs to Happen Before v75

> [!IMPORTANT]
> The training reward is NOT the bottleneck. More training will not fix this. The bottleneck is **observation fidelity** on hardware.

### Fix 1 (Critical): Retrain VE on model_10000 data
The current VE was trained on earlier policy rollouts. Collect new VE data from model_10000 sim rollouts and retrain. The motion patterns are different enough that the old VE extrapolates wrongly.

### Fix 2 (Critical): Zero VE during prepos  
In , mask  when  or when joint feedback is all-zero. The VE cannot be trusted when the robot is still settling.

### Fix 3 (Important): Observation noise DR in sim
Add to simulation training:
- Gaussian noise on  (std ≈ 0.2 m/s) to match VE inaccuracy
- Joint position quantization noise (servo resolution ≈ 0.01 rad)  
- Periodic obs zeroing (10% of steps) to match prepos dropout

### Fix 4 (Applied): Stronger reward penalties
: -0.05 → **-0.20** | : -0.08 → **-0.25** (already applied to )

### Hardware v75 — Prerequisites
1. ⬜ Collect new VE dataset from model_10000 rollouts
2. ⬜ Retrain VE and export new ONNX to 
3. ⬜ Add prepos VE zeroing to 
4. ⬜ (Optional) Add obs noise DR to sim
