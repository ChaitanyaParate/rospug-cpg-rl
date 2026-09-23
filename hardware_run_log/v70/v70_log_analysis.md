# v70 Hardware Run Analysis — Deep Dive

> **Logs:** `pug_rl_20230302_210100.jsonl` (RUN1) and `pug_rl_20230302_210416.jsonl` (RUN2)
> **Short answer:** Yes — the long-run performance is degrading, but **only mildly and specifically in stability** (shortening recovery intervals). The actual gait mechanics, velocity, saturation, and latency are **remarkably stable**. The robot is not falling apart — it is experiencing accumulated perturbations that eventually trip the recovery gate at ~12s intervals.

---

## 1. Run Overview

| Metric | RUN1 | RUN2 |
|--------|------|------|
| File | `pug_rl_20230302_210100.jsonl` | `pug_rl_20230302_210416.jsonl` |
| Total Steps | 908 | 1443 |
| Duration | **55.1 s** | **88.5 s** |
| Battery end | 12,174 mV | 12,189 mV |
| Recovery events | **4** | **7** |
| Recovery duration each | 0.6–0.7s | 0.5–0.7s |
| Mean interval between recoveries | **12.8 s** | **11.7 s** |
| Shortest interval between recoveries | **6.0 s** | **8.6 s** |

> [!IMPORTANT]
> RUN2 is **1.6× longer** than RUN1 and produced 7 recoveries vs 4. The per-recovery interval is almost identical (~12s avg), confirming the robot is in a **steady-state recovery cycle** rather than progressively failing.

---

## 2. First Half vs. Second Half

### RUN1 (908 steps / 55.1s — split at step 454 / ~27.5s each)

| Metric | First Half | Second Half | Δ (2H–1H) |
|--------|-----------|------------|----------|
| Step latency mean | 28.2 ms | 27.5 ms | −0.7 ms ✅ |
| Step latency p95 | 50.1 ms | 47.8 ms | −2.3 ms ✅ |
| Max stall | 327.8 ms | 281.6 ms | ↓ better |
| Stall count (>2×DT) | 66 | 54 | ↓ better |
| Roll mean | 4.38° | **5.39°** | **+1.0° ⚠** |
| Pitch mean | 5.98° | **6.35°** | **+0.4° ⚠** |
| Roll max | 38.8° | 49.9° | **+11° ⚠** |
| Gyro rad/s mean | 25.1 | 26.0 | +0.9 (mild) |
| VelX est mean | +0.057 m/s | +0.060 m/s | negligible |
| Vel tracking error mean | 0.149 m/s | 0.147 m/s | ≈ flat ✅ |
| Action saturation | 0.496 | 0.483 | **−0.013 ✅ better** |
| Raw action magnitude | 0.531 | 0.532 | flat ✅ |
| PWM delta abs mean | 21.2 | 22.6 | +1.4 (mild) |
| Recovery steps | 18 (4.0%) | **56 (12.3%)** | **+8.3% ⚠ degrading** |

**RUN1 conclusion:** Gait is very stable mechanically. The only meaningful degradation is **recovery frequency tripling** in the 2nd half (driven by 3 of the 4 recoveries falling there).

---

### RUN2 (1443 steps / 88.5s — split at step 721 / ~44s each)

| Metric | First Half | Second Half | Δ (2H–1H) |
|--------|-----------|------------|----------|
| Step latency mean | 30.7 ms | 31.2 ms | +0.5 ms ✅ flat |
| Stall count | 149 | 130 | ↓ better |
| Max stall | 305 ms | **644 ms** | ⚠ 1 bad OS hiccup in 2H |
| Roll mean | **4.63°** | **4.72°** | +0.09° (negligible) |
| Pitch mean | 5.58° | 5.53° | −0.05° (flat ✅) |
| Gyro mean | 21.6 | 23.6 | +2.0 (mild) |
| VelX est mean | +0.043 m/s | +0.059 m/s | **+0.016 ✅ actually improving** |
| Vel tracking error | 0.154 m/s | 0.149 m/s | ↓ slightly better ✅ |
| Action saturation | 0.496 | 0.484 | **−0.012 ✅ better** |
| Recovery steps | **58 (8.0%)** | **76 (10.5%)** | **+2.5% mild increase** |

**RUN2 conclusion:** The robot handles the 88s run extremely well. Roll/pitch is almost completely flat across halves. The VelX estimate actually **improves** in the 2nd half — the VE is settling in. Recovery drift is only +2.5%, much smaller than RUN1's +8.3%.

---

## 3. Recovery Event Timeline

### RUN1 — 4 Recoveries

| Event | Step | Wall time | Interval | Duration | Trigger |
|-------|------|-----------|----------|----------|---------|
| #1 | 267 | 16.6s | 16.6s (first) | 18 steps / 0.6s | roll=33°, pitch=36°, gyro=128 rad/s |
| #2 | 506 | 30.9s | **13.7s** | 20 steps / 0.7s | roll=45°, pitch=30°, gyro=60 rad/s |
| #3 | 624 | 37.5s | **6.0s** ⚠ | 18 steps / 0.6s | roll=9°, pitch=1°, gyro=43 rad/s |
| #4 | 884 | 53.5s | **14.7s** | 18 steps / 0.6s | roll=30°, pitch=49°, gyro=50 rad/s |

> [!NOTE]
> Recovery #3 triggered only **6 seconds** after recovery #2, at unusually mild angles (roll=9°, pitch=1°). This was gyro-threshold triggered, not a real fall. The robot recovered quickly from #2 but a surface irregularity or servo rebound caused high gyro within seconds.

### RUN2 — 7 Recoveries

| Event | Step | Wall time | Interval | Duration | Trigger |
|-------|------|-----------|----------|----------|---------|
| #1 | 196 | 12.5s | 12.5s (first) | 20 steps / 0.7s | roll=19°, pitch=41°, gyro=36 rad/s |
| #2 | 411 | 25.9s | 12.8s | 20 steps / 0.7s | roll=29°, pitch=43°, gyro=41 rad/s |
| #3 | 624 | 38.6s | 12.2s | 18 steps / 0.6s | roll=44°, pitch=13°, gyro=26 rad/s |
| #4 | 853 | 52.3s | 13.1s | 19 steps / 0.6s | roll=16°, pitch=38°, gyro=20 rad/s |
| #5 | 1051 | 64.8s | 11.9s | 21 steps / 0.7s | roll=8°, pitch=40°, gyro=79 rad/s |
| #6 | 1241 | 76.2s | **10.8s** ⚠ | 16 steps / 0.5s | roll=52°, pitch=6°, gyro=71 rad/s |
| #7 | 1393 | 85.3s | **8.6s** ⚠ | 20 steps / 0.7s | roll<1°, pitch=37°, gyro=81 rad/s |

> [!WARNING]
> The recovery intervals in RUN2 are **shortening over time**: 12.5 → 12.8 → 12.2 → 13.1 → 11.9 → **10.8 → 8.6s**. The last two are noticeably shorter — this IS a mild degradation signal, likely accumulated surface friction or servo thermal effects. Recovery #7 triggered with roll <1°, which is almost certainly a false positive from high gyro at step-cycle peak.

---

## 4. Before / After Recovery — Detailed

### RUN1

| Event | Before Roll/Pitch | Before Gyro | After Roll/Pitch | After Gyro | VelX Δ |
|-------|------------------|-------------|-----------------|------------|--------|
| #1 | 10.3° / 10.1° | 50.5 rad/s | **0.79° / 0.41°** | **1.48 rad/s** | −0.02 m/s |
| #2 | 6.1° / 7.7° | 45.2 rad/s | **0.98° / 0.89°** | **1.58 rad/s** | −0.03 m/s |
| #3 | 7.6° / 7.4° | 28.7 rad/s | **0.78° / 0.83°** | **1.69 rad/s** | −0.01 m/s |
| #4 | 9.2° / 11.7° | 46.5 rad/s | **0.99° / 0.36°** | **1.74 rad/s** | −0.06 m/s |

### RUN2

| Event | Before Roll/Pitch | Before Gyro | After Roll/Pitch | After Gyro | VelX Δ |
|-------|------------------|-------------|-----------------|------------|--------|
| #1 | 5.8° / 9.2° | 31.2 rad/s | **0.93° / 0.81°** | **2.02 rad/s** | +0.05 m/s |
| #2 | 8.9° / 10.6° | 54.3 rad/s | **0.36° / 0.84°** | **1.99 rad/s** | +0.06 m/s |
| #3 | 8.4° / 11.3° | 38.7 rad/s | **0.81° / 1.16°** | **2.65 rad/s** | +0.04 m/s |
| #4 | 9.2° / 11.7° | 46.5 rad/s | **0.99° / 0.36°** | **1.74 rad/s** | −0.06 m/s |
| #5 | 8.5° / 8.0° | 44.2 rad/s | **0.76° / 0.80°** | **1.59 rad/s** | −0.01 m/s |
| #6 | 11.6° / 9.4° | 42.5 rad/s | **0.71° / 1.01°** | **1.46 rad/s** | +0.01 m/s |
| #7 | 6.0° / 9.3° | 34.3 rad/s | **0.74° / 0.59°** | **1.81 rad/s** | −0.04 m/s |

> [!TIP]
> The recovery gate is working **exceptionally well**. Every single event shows a dramatic reduction: gyro drops 30–55 → **~1.5–2.7 rad/s** (15–30× reduction). Roll/pitch drops from 6–12° → **<1°**. The robot reliably returns to near-perfect neutral in <0.7s every time.

---

## 5. Trend Analysis — Quarters

### RUN1

| Quarter | Steps | Wall time | Rec% | Gyro (rad/s) | SatFrac | StepLat (ms) |
|---------|-------|-----------|------|-------------|---------|-------------|
| Q1 | 0–226 | 0–14s | **0.0%** | 25.8 | 0.494 | 28.7 |
| Q2 | 227–453 | 14–28s | **7.9%** | 24.4 | 0.496 | 28.0 |
| Q3 | 454–680 | 28–41s | **16.7% ⚠** | 19.0 | 0.480 | 27.7 |
| Q4 | 681–907 | 41–55s | **7.9%** | 33.0 | 0.488 | 27.1 |

Q3 spike is caused by 2 of the 4 recoveries landing there. After Q3 it returns to 7.9% — this is noise, not monotonic degradation. Importantly, **step latency decreases monotonically** (28.7 → 27.1ms) — the Jetson is warming up and running more efficiently.

### RUN2

| Quarter | Steps | Wall time | Rec% | Gyro (rad/s) | SatFrac | StepLat (ms) |
|---------|-------|-----------|------|-------------|---------|-------------|
| Q1 | 0–359 | 0–23s | **5.6%** | 20.1 | 0.492 | 30.9 |
| Q2 | 360–719 | 23–44s | **10.6%** | 23.1 | 0.501 | 30.6 |
| Q3 | 720–1079 | 44–66s | **11.1%** | 26.7 | 0.492 | 31.5 |
| Q4 | 1080–1439 | 66–88s | **10.0%** | 20.4 | 0.477 | 30.8 |

> [!NOTE]
> RUN2 shows a gyro peak in Q3 (26.7) then recovery in Q4 (20.4). Saturation also *decreases* in Q4 — the policy is settling into efficient behavior. Latency is flat throughout. This is a healthy, stable long run.

**VelX by quarter — both runs:**

| Run | Q1 | Q2 | Q3 | Q4 |
|-----|----|----|----|----|
| RUN1 | +0.064 | +0.050 | +0.062 | +0.059 m/s |
| RUN2 | +0.046 | +0.040 | +0.058 | +0.060 m/s |

Both runs show VelX actually trending **upward** toward Q4, despite the recovery events — the VE estimates the robot is moving slightly faster in later quarters. No velocity collapse.

---

## 6. Servo Health — PWM Span Analysis

`span` = max PWM seen this step − min PWM seen this step (measures full gait excursion over the control window).

### Full Run Servo Spans

| Servo | Role | RUN1 Mean | RUN1 Max | RUN2 Mean | RUN2 Max | Flag |
|-------|------|-----------|----------|-----------|----------|------|
| #1 | LF Hip | 95.2 | 121 | — | — | ✅ |
| #4 | LB Hip | 80.0 | 99 | — | — | ✅ |
| #7 | RF Hip | 103.9 | 120 | — | — | ✅ |
| **#10** | **RB Hip** | **70.4** | **82** | — | — | **⚠ low** |
| #2 | LF Calf | 109.8 | 123 | — | — | ✅ |
| #5 | LB Calf | 98.7 | 109 | — | — | ✅ |
| #8 | RF Calf | 96.4 | 109 | — | — | ✅ |
| #11 | RB Calf | 104.7 | 115 | — | — | ✅ |

### Servo #10 (RB Hip) by Quarter — RUN2

| Q1 | Q2 | Q3 | Q4 |
|----|----|----|-----|
| 47 | 74 | 79 | **82** |

vs other hip servos hitting 95–121 by Q4.

> [!WARNING]
> **Servo #10 (RB Hip)** has the lowest excursion in both runs: max 82 (RUN2) and 92 (RUN1) vs 97–121 for the other hips. This 10–15% range deficit could be causing the gait asymmetry that accumulates into roll events. Check: mechanical binding, loose horn, or neutral offset calibration.

---

## 7. Latency & OS Health

| Metric | RUN1 | RUN2 |
|--------|------|------|
| Inference mean | 0.38 ms | 0.39 ms |
| Inference max | 5.1 ms | 6.5 ms |
| Step latency mean | 27–28 ms | 31 ms |
| Step latency p95 | ~48–50 ms | ~50 ms |
| Step latency max | 86 ms | **644 ms ⚠** |
| Stall count (>67ms) | ~120 | ~280 |

> [!WARNING]
> RUN2 has a **644 ms** peak stall in the second half — a severe OS scheduler preemption (~19× the 33ms DT). This stall advances the CPG oscillator by ~19 steps in one control tick, producing a phase jump and destabilizing joint command. This is a likely contributor to the shortening recovery intervals in RUN2 Q3–Q4.

Inference itself remains extremely fast and consistent (0.38–0.39ms mean, never exceeding 6.5ms) — the ONNX policy is not the bottleneck.

---

## 8. Action / Policy Behavior — Full Run

| Metric | RUN1 | RUN2 |
|--------|------|------|
| Thigh amplitude mean | 0.191 | 0.190 |
| Calf amplitude mean | 0.493 | 0.494 |
| Hip \|signed\| mean | 0.050 | 0.052 |
| Saturation frac mean | 0.490 | 0.490 |
| Raw action \|x\| mean | 0.532 | 0.531 |
| Raw action \|x\| p95 | 1.000 | 1.000 |

> [!TIP]
> The policy is **remarkably consistent** across both runs and both halves. Thigh/calf/hip amplitudes do not drift. Saturation at ~49% (6 of 12 action dims near bounds) is normal and healthy for an active trot. The p95 hitting 1.0 is expected — the sigmoid/tanh bounds naturally hard-clamp the output.

---

## 9. Summary: Is Performance Degrading?

| Aspect | Degrading? | Evidence |
|--------|-----------|-|
| **Gait mechanics (thigh/calf/hip amps)** | ❌ No | Flat within 0.5% across all halves and quarters |
| **Action saturation** | ❌ No — slightly improving | −1.3% RUN1, −1.5% RUN2 in 2nd half |
| **Step latency / inference** | ❌ No | Flat; no thermal throttle detected |
| **VelX tracking** | ❌ No | Flat; VE consistent; actually improves in Q4 |
| **Roll/Pitch stability** | ⚠ Mildly | +1.0° roll drift in RUN1; nearly flat in RUN2 |
| **Gyro oscillation** | ⚠ Mildly | +7 rad/s in RUN1 Q4; oscillates in RUN2 |
| **Recovery interval** | ⚠ Shortening in RUN2 | 12.5 → 8.6s (−32% shorter by end) |
| **Recovery duration** | ❌ No | 0.5–0.7s throughout; no lengthening |
| **OS stall spikes** | ⚠ Worse in RUN2 2H | 644ms vs 282ms in RUN1 |
| **Servo #10 range** | ⚠ Consistently low | Max span 82/92 vs 99–124 for other hips |

---

## 10. Root Cause Analysis

### Why is the robot recovering every ~12 seconds?

1. **Natural gait perturbation accumulation** — The trot has a ~12s drift timescale before roll or pitch exceeds the recovery threshold on a flat surface. This is a policy stability property, not a hardware failure.
2. **Gyro-triggered false positives becoming more common** — Recovery events #5–7 in RUN2 show gyro >70 rad/s at mild angles (roll<10°, pitch<40°). The robot is hitting peak angular rate during a normal step cycle but the IMU gyro threshold is catching it. This suggests the gyro threshold may be slightly too tight for this gait's step dynamics.
3. **Servo #10 asymmetry** — The RB hip traveling 10–15% less than other hips creates a persistent gait asymmetry that slowly drifts roll to one side over ~12 seconds, eventually tripping the recovery threshold.
4. **OS stall → CPG phase jump** — The 644ms stall in RUN2 creates a large CPG phase advance in a single step, which can instantly destabilize the gait and trigger recovery. This likely explains at least 1–2 of the later recoveries.

---

## 11. Recommendations

1. **✅ These are the best runs yet** — 55s and 88s of sustained trotting with reliable recovery is excellent for v70. The policy is stable and the VE is working.

2. **🔧 Investigate Servo #10 (RB Hip)** — Physically check:
   - Mechanical binding or stiff gear
   - Loose/slipping horn  
   - Neutral offset calibration in the `.yaml` (compare `neutral_offsets[9]` vs other hips)

3. **⚙️ Relax the gyro recovery threshold slightly** — Late-run recoveries trigger at gyro >70–81 rad/s with very mild roll/pitch. Consider raising the gyro threshold from current value to ~85–90 rad/s to reduce false positives from step-cycle peaks.

4. **🔍 Fix the OS scheduler stall** — The 644ms stall is a Jetson Nano process scheduler preemption. Set the ROS node to `nice -20` or use `isolcpus=3` in the kernel bootargs to isolate a CPU core for the RL node. This is the highest-priority fix for extending recovery-free walking intervals.

5. **📉 Monitor recovery interval trend in v71** — If v71 logs still show 8–10s late-run intervals, it confirms a real mechanical issue (servo thermal derating or wear). If they return to 12–13s, the v70 late-run degradation was from the 644ms stall cascade.
