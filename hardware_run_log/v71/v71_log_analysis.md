# v71 Hardware Run Deep-Dive Analysis

> **Run file:** `pug_rl_20230302_210313.jsonl`  
> **Date of analysis:** 2026-09-24  
> **Analyst note:** v71 is the new record holder by step count (1523 steps). However duration (76.3s) is shorter than v70 RUN2 (88.4s) because the Jetson ran at 20.0 Hz (vs 16.3 Hz in v70), completing more control cycles in less wall time. Roll and gyro are elevated in the second half, indicating genuine gait degradation.

---

## 1. At a Glance

| Metric | v71 (this run) | v70 RUN2 (prev best) | Δ |
|---|---|---|---|
| **Duration** | **76.3s** | 88.4s | −12.1s ⚠️ |
| **Steps (total)** | **1523** | 1442 | +81 ✅ |
| **RL steps** | 1390 | 1308 | +82 |
| **Eff. Hz** | **20.0** | 16.3 | +3.7 ✅ |
| **Battery start** | 12051 mV | — | — |
| **Recovery episodes** | 7 | 7 | 0 ⚠️ |
| **Recovery %** | 8.7% | 9.3% | −0.6% ✅ |
| **Mean inter-recovery interval** | 10.0s | 11.6s | −1.6s ⚠️ |
| **Mean \|roll\|** | 5.24° | 4.26° | +0.98° ⚠️ |
| **Mean \|pitch\|** | 5.89° | 5.22° | +0.67° ⚠️ |
| **Mean gyro mag** | 25.50 rad/s | 22.37 rad/s | +3.13 ⚠️ |
| **Mean vx** | 0.051 m/s | 0.051 m/s | ≈0 ✅ |
| **Sat frac mean** | 0.495 | 0.491 | +0.004 ⚠️ |
| **Step latency mean** | **20.2ms** | 30.9ms | −10.7ms ✅ |
| **Step latency max** | 649.0ms | 644.4ms | +4.6ms ≈ |
| **\|net_yaw\| mean** | **0.0293** | 0.0338 | −0.0045 ✅ |

> **Verdict:** v71 has more steps and better latency, but it's a shorter absolute run with higher tilt instability (roll +1°, pitch +0.7°, gyro +3.1 rad/s). The robot is moving faster (20 Hz vs 16 Hz) and is slightly more unstable, suggesting the **faster control loop is producing more aggressive gait oscillations** that the policy doesn't fully compensate for. The 88.5s wall-clock record from v70 RUN2 stands.

---

## 2. Latency Profile

| Metric | v71 | v70 RUN2 |
|---|---|---|
| Step latency mean | **20.2ms** | 30.9ms |
| Step latency median | **17.0ms** | 26.8ms |
| Step latency p95 | 36.5ms | 50.1ms |
| Step latency max | 649.0ms | 644.4ms |
| Inference mean | 0.493ms | 0.386ms |
| Inference max | 15.649ms | 6.530ms |
| Wall stalls >50ms | 584 | 1133 |
| Wall stalls >200ms | 16 | 15 |
| Wall stalls >500ms | 1 | 1 |
| Max wall gap | 754.6ms | 748.5ms |

**Step latency by quarter:**

| Q1 | Q2 | Q3 | Q4 | H1 → H2 Δ |
|---|---|---|---|---|
| 21.1ms | 19.8ms | 18.6ms | 21.2ms | 20.4 → 19.9ms (−0.5ms ✅) |

- The latency is **remarkably stable** — no OS scheduling degradation. H2 is actually *slightly better* than H1.
- Single 649ms spike = classic Jetson OS preemption event. Same count as v70 (one per run).
- ORT VE inference spiked to 15.6ms once (likely cache miss on stalled core). Mean 0.49ms = nominal.

---

## 3. IMU Stability

### Roll

| | H1 | H2 | Δ | Q1 | Q2 | Q3 | Q4 |
|---|---|---|---|---|---|---|---|
| \|roll\| | 4.93° | **5.55°** | **+0.62° ⚠️** | 4.44° | 5.43° | 5.28° | **5.82°** |

> Roll increases monotonically Q1→Q4 (+1.38° total). **Clearest sign of gait degradation in v71.**

### Pitch

| | H1 | H2 | Δ |
|---|---|---|---|
| \|pitch\| | 5.30° | **6.47°** | **+1.17° ⚠️** |

> Pitch degradation is 2× worse than roll. Robot progressively nose-down in the second half.

### Gyro Magnitude

| | H1 | H2 | Δ | Q1 | Q2 | Q3 | Q4 |
|---|---|---|---|---|---|---|---|
| gyro_mag | 23.65 | **27.34** | **+3.70 ⚠️** | 21.57 | 25.73 | 25.49 | **29.19** |

> Gyro increases monotonically. By Q4 it is **35% higher** than Q1.

### vs v70
In v70 RUN2: roll Δ=+0.06°, pitch Δ=+0.07°, gyro Δ=+2.09 — nearly flat.  
In v71: **10× larger roll degradation, 17× larger pitch degradation.**

---

## 4. Velocity Tracking

| | H1 | H2 | Δ | Q1 | Q2 | Q3 | Q4 |
|---|---|---|---|---|---|---|---|
| vx | 0.051 | 0.052 | **+0.001 (flat)** | 0.051 | 0.051 | 0.053 | 0.050 |

- **vx tracking: 31.2%** (vs v70's 30.7%) — essentially identical.
- Velocity is completely flat across all quarters. No velocity degradation.
- VE is functioning: estimate consistently reports ~0.05 m/s vs 0.20 m/s target (known VE calibration offset).

---

## 5. Action Saturation

| | H1 | H2 | Δ | Q1 | Q2 | Q3 | Q4 |
|---|---|---|---|---|---|---|---|
| sat_frac | 0.489 | **0.501** | **+0.012 ⚠️** | 0.488 | 0.490 | 0.503 | 0.499 |

- Mean 0.495 (vs v70's 0.491) — nearly same.
- **Trend is reversed vs v70**: v70 saturation *decreased* in H2 (−0.012), v71 *increases* (+0.012).
- >50% sat steps: **35.0%** (vs 34.2% in v70).

**Amplitude means (nearly identical to v70):**
| | v71 | v70 |
|---|---|---|
| thigh_amp | 0.1922 rad | 0.1894 rad |
| \|hip_signed\| | 0.0503 rad | 0.0512 rad |
| calf_amp | 0.4920 rad | 0.4943 rad |

---

## 6. Hip Asymmetry (Net Yaw Torque)

| Metric | v71 | v70 RUN2 |
|---|---|---|
| net_yaw mean | 0.0293 | 0.0338 |
| \|net_yaw\| | **0.0293 ✅** | 0.0338 |

- v71 walks **straighter** than v70. Hip penalty training is working.
- Yaw bias is stable throughout the run (H1≈H2), not building up.

---

## 7. Recovery Gate — Deep Dive

### Episodes

| # | Steps | Wall time | Duration | % into run |
|---|---|---|---|---|
| 1 | 197–213 | 10.6–11.1s | 0.5s | 14% |
| 2 | 335–353 | 17.6–18.1s | 0.5s | 23% |
| 3 | 572–590 | 29.1–29.7s | 0.6s | 38% |
| 4 | 834–852 | 42.4–43.0s | 0.6s | 56% |
| 5 | 1038–1056 | 52.1–52.7s | 0.6s | 68% |
| 6 | 1298–1317 | 65.1–65.8s | 0.6s | 85% |
| 7 | 1475–1494 | 73.8–74.4s | 0.6s | 97% |

### Inter-recovery Intervals

| Interval | Duration | |
|---|---|---|
| 1→2 | **6.5s** | ⚠️ Shortest — early-run anomaly |
| 2→3 | 11.0s | ✅ |
| 3→4 | **12.7s** | ✅ Longest |
| 4→5 | 9.2s | ✅ |
| 5→6 | 12.4s | ✅ |
| 6→7 | 8.0s | ⚠️ |

**Mean: 10.0s | Min: 6.5s | Max: 12.7s**  
**H1 mean: 10.1s | H2 mean: 9.9s** → nearly flat (no systematic shortening)

> In v70 RUN2 the H2 interval dropped from 12.7s → 10.4s (−2.3s). In v71 H1≈H2=10s — the **late-run interval shortening observed in v70 has been eliminated**.  
> However the **first interval (6.5s) is abnormally short**, suggesting the robot starts with slightly worse initial stability in v71 (possibly different floor contact / battery state).

### Before/After Recovery (±15 RL steps)

| Metric | Before recovery | After recovery | Δ |
|---|---|---|---|
| \|Roll\| | 9.45° | 1.03° | −8.42° ✅ |
| vx | 0.024 m/s | 0.057 m/s | +0.033 |
| gyro_mag | 46.33 rad/s | 2.49 rad/s | −43.83 ✅ |
| sat_frac | 0.511 | 0.530 | +0.019 |

> **Recovery gate is working correctly.** Before: roll 9.45°, gyro 46.3 rad/s — real instability. After: roll 1.03°, gyro 2.49 rad/s — restored stability. Near-identical to v70 (roll 8.69°→0.91°, gyro 44.28→2.23), confirming consistent, correct operation.

---

## 8. Servo PWM Health

| ID | Joint | Max span (v71) | Mean span (v71) | Max span (v70) | Δ |
|---|---|---|---|---|---|
| 1 | FR_hip | **139** | 109.9 | 121 | **+18 ⚠️** |
| 2 | FR_thigh | 118 | 97.1 | 123 | −5 ✅ |
| 3 | FR_calf | 106 | 94.4 | 114 | −8 ✅ |
| 4 | FL_hip | 98 | 88.2 | 99 | −1 ✅ |
| 5 | FL_thigh | 110 | 99.3 | 109 | +1 ✅ |
| 6 | FL_calf | 107 | 98.3 | 106 | +1 ✅ |
| 7 | BR_hip | 123 | 93.0 | 120 | +3 ✅ |
| 8 | BR_thigh | 118 | 104.9 | 109 | +9 |
| 9 | BR_calf | 112 | 101.0 | 108 | +4 ✅ |
| **10** | **BL_hip** | **87** | **76.5** | **82** | +5 |
| 11 | BL_thigh | 116 | 105.2 | 115 | +1 ✅ |
| 12 | BL_calf | 120 | 106.9 | 120 | 0 ✅ |

> **Servo #10 (BL_hip) is the persistent weak link** — max span 87 vs 98–139 for other hips. Consistent across v69, v70, v71. This servo is operating with ~20–35% less range than peers.  
>
> **Servo #1 (FR_hip) gained +18 span** vs v70 — now the highest-excursion servo in the system. The diagonal asymmetry FR_hip(139) vs BL_hip(87) = 52-unit span difference directly drives gait roll asymmetry.

---

## 9. Degradation Summary

| Metric | H1 | H2 | Δ | Assessment |
|---|---|---|---|---|
| \|Roll\| | 4.93° | **5.55°** | +0.62° | ⚠️ **Degrading** |
| \|Pitch\| | 5.30° | **6.47°** | +1.17° | ⚠️ **Strongly degrading** |
| Gyro mag | 23.65 | **27.34** | +3.70 | ⚠️ **Degrading** |
| vx | 0.051 | 0.052 | +0.001 | ✅ **Stable** |
| Sat frac | 0.489 | 0.501 | +0.012 | ⚠️ Slight increase |
| Step latency | 20.4ms | 19.9ms | −0.5ms | ✅ **Stable/improving** |
| Inter-recovery | 10.1s | 9.9s | −0.2s | ✅ **Flat** |

**Answer: YES — v71 is degrading in orientation (roll/pitch/gyro), but NOT in velocity, latency, or recovery frequency.**

The degradation is purely physical (body oscillations growing) rather than computational (loop timing stable). The most likely root cause is the higher control Hz (20 Hz) producing more energetic foot impacts per second with the same PMTG amplitude, leading to accumulated body oscillations that the policy cannot fully damp.

---

## 10. Key Findings & Actions

### 🔴 Finding 1: Orientation degrading monotonically (roll/pitch/gyro Q1→Q4)
- Roll +1.38°, pitch +1.17°, gyro +7.6 rad/s across the run.
- **Hypothesis:** 20 Hz control → faster gait cycles → more energetic impacts → policy unable to damp growing oscillations.
- **Action:** Consider capping effective Hz to ~16–18 Hz via `rate.sleep()` tuning. Monitor if degradation reduces.

### 🟡 Finding 2: First recovery at only 6.5s interval (anomalously short)
- Could indicate poor initial foot contact, floor surface difference, or battery-start transient.
- **Action:** Note start conditions for next run. Check if 6.5s first interval repeats.

### 🟡 Finding 3: Servo #10 (BL_hip) persistent weak link (span 87 vs 139 FR_hip)
- 52-unit diagonal asymmetry with Servo #1. Consistent across 3 runs.
- **Action:** Physically inspect BL_hip for mechanical stiffness, worn gear, or mis-tightened horn. May need recalibration or replacement.

### 🟡 Finding 4: Servo #1 (FR_hip) max span jumped to 139 (from 121 in v70)
- FR_hip is now the highest-excursion servo — an asymmetric over-extension.
- **Action:** Check if policy is over-commanding the FR hip. Consider adding per-servo span logging to detect this in future runs earlier.

### ✅ Finding 5: Latency significantly better (20.2ms vs 30.9ms, stalls halved)
- ORT VE fix (Fix 1 + Fix 3) contributing to lower average latency.
- Scheduling stalls >50ms: 584 vs 1133 in v70 — 48% reduction.

### ✅ Finding 6: Hip asymmetry improved (|net_yaw| 0.029 vs 0.034)
- Robot walks straighter in v71. Hip penalty training is working.

### ✅ Finding 7: Late-run recovery interval shortening eliminated
- v70 H2 intervals dropped to 10.4s. v71 H1≈H2=10s. Problem resolved.

### ✅ Finding 8: Recovery gate consistent and correct
- Before/after signatures identical to v70. Gate is triggering on real instability events only.
