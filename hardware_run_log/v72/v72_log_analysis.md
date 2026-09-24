# v72 vs v71 Hardware Run Deep-Dive Analysis

> **v72 file:** `pug_rl_20230302_210126.jsonl`  
> **Model:** Same `policy.onnx` as v71. `ctrl_hz=16` set in launch file.  
> **User verdict: "v71 was better"** — confirmed by data (52.1s vs 76.3s).

---

## 1. At a Glance

| Metric | v71 | v72 | Δ | Winner |
|---|---|---|---|---|
| **Duration** | **76.3s** | 52.1s | −24.2s | **v71** |
| **Steps (total)** | **1523** | 1090 | −433 | **v71** |
| **Eff. Hz** | 20.0 | 20.9 | +0.9 | ⚠️ See §2 |
| **Battery start** | 12051 mV | **11923 mV** | −128 mV | v71 |
| **Recovery episodes** | 7 | **5** | −2 | v72 |
| **Recovery %** | 8.7% | 9.2% | +0.5% | v71 |
| **Mean inter-rec interval** | 10.0s | 9.5s | −0.5s | v71 |
| **H2 inter-rec interval** | **9.9s** | 7.7s | −2.2s | **v71** |
| **Mean \|roll\|** | **5.24°** | 6.31° | +1.07° | **v71** |
| **Mean \|pitch\|** | **5.89°** | 7.25° | +1.36° | **v71** |
| **Mean gyro** | **25.50 rad/s** | 28.57 rad/s | +3.07 | **v71** |
| **Mean vx** | 0.051 m/s | 0.070 m/s | +0.019 | — (VE artifact) |
| **Sat frac mean** | **0.495** | 0.503 | +0.008 | **v71** |
| **Step latency mean** | 20.2ms | **19.1ms** | −1.1ms | v72 |
| **Max wall gap** | 754.6ms | **324.7ms** | −429.9ms | **v72** |
| **\|net_yaw\| mean** | 0.0293 | **0.0159** | −0.0134 | **v72** |
| **lat_hip_asym mean** | 0.0519 | **0.0505** | −0.0014 | **v72** |
| **FR_hip max span** | 139 | **118** | −21 | **v72** |
| **BL_hip max span** | 87 | **106** | +19 | **v72** |

> **Verdict:** v71 is the better run overall. v72 terminated 24s earlier, was consistently more unstable (roll +1.07°, pitch +1.36°, gyro +3.07 rad/s), and showed much stronger H2 degradation (inter-rec interval 11.3s→7.7s). However, v72 has genuinely better servo diagonal balance — the FR/BL hip asymmetry has meaningfully reduced. The shorter run appears driven by lower battery voltage (−128mV) and a still-unresolved Hz control issue.

---

## 2. 🚨 Critical Finding: ctrl_hz=16 Did NOT Reduce Effective Hz

**The metadata header confirms `ctrl_hz=16` was passed to the node. Yet effective Hz = 20.9 Hz.**

| | v71 (ctrl_hz=30) | v72 (ctrl_hz=16) | Expected v72 |
|---|---|---|---|
| Target Hz | 30 | **16** | **16** |
| Actual Hz | 20.0 | **20.9** | ~16 |
| Step lat mean | 20.2ms | 19.1ms | ~19ms |
| Expected period | 33ms | **62.5ms** | 62.5ms |
| Actual period | ~50ms | ~47.8ms | 62.5ms |

**Explanation:** `rospy.Rate(16)` enforces a 62.5ms cycle. Each step takes ~19ms. `rate.sleep()` should add ~43ms. So effective Hz should be ~16 Hz. Yet it's 20.9 Hz.

**Most likely cause:** The Jetson deployment on the robot did NOT pick up the updated `ctrl_hz` ROS parameter. The node likely still read `ctrl_hz=30` from a stale cached parameter server, sleeping only ~14ms per step → effective ~50ms period → ~20 Hz.

> **Action for next run:** Confirm parameter with `rosparam get /pug_rl/ctrl_hz` immediately after launch. If it reads 30, the node is not reading the launch file param correctly. Also check if `startup_ramp_steps` and `prepos_steps` were updated (32 and 16 respectively at 16 Hz).

---

## 3. Latency Profile

| Metric | v71 | v72 |
|---|---|---|
| Step mean | 20.2ms | **19.1ms** |
| Step median | 17.0ms | **16.9ms** |
| Step p95 | 36.5ms | **33.2ms** |
| Step max | **649ms** | **76.2ms** |
| Wall stalls >50ms | 584 | **346** |
| Wall stalls >200ms | 16 | **10** |
| Wall stalls >500ms | **1** | **0** |
| Max wall gap | 754.6ms | **324.7ms** |

**v72 has the best latency profile of any run so far.** Max wall gap halved from 754ms → 324ms. Zero 500ms+ stalls. The Jetson OS scheduler ran unusually cleanly in v72. The ORT inference is also consistent (max 76ms in step, not a separate inference spike).

**Quarter breakdown:**

| | Q1 | Q2 | Q3 | Q4 | H1→H2 Δ |
|---|---|---|---|---|---|
| v72 step lat (ms) | 18.9 | 18.9 | 19.3 | 19.3 | +0.4ms (stable) |
| v71 step lat (ms) | 21.1 | 19.8 | 18.6 | 21.2 | −0.5ms (stable) |

Both runs have stable latency throughout. Latency is not the cause of v72's early termination.

---

## 4. IMU Stability

### Summary

| | Mean | p95 | Max | H1 | H2 | Δ |
|---|---|---|---|---|---|---|
| v72 \|roll\| | **6.31°** | 22.05° | 47.4° | 5.80° | 6.82° | **+1.02°** |
| v71 \|roll\| | 5.24° | 18.32° | 48.21° | 4.93° | 5.55° | +0.62° |
| v72 \|pitch\| | **7.25°** | 23.6° | 42.8° | 6.59° | 7.91° | **+1.32°** |
| v71 \|pitch\| | 5.89° | 19.84° | 43.38° | 5.30° | 6.47° | +1.17° |
| v72 gyro | **28.57 rad/s** | 81.6 | 148.4 | 25.37 | 31.78 | **+6.41** |
| v71 gyro | 25.50 rad/s | 69.73 | 157.15 | 23.65 | 27.34 | +3.70 |

### Quarterly Breakdown — Roll

| | Q1 | Q2 | Q3 | Q4 | Total drift |
|---|---|---|---|---|---|
| v72 | 5.51° | 6.11° | 6.45° | 7.18° | **+1.67°** |
| v71 | 4.44° | 5.43° | 5.28° | 5.82° | +1.38° |

v72 starts *higher* than v71 (5.51° vs 4.44°) and ends higher (7.18° vs 5.82°). The robot was less stable from step 1 and degraded faster.

### Quarterly Breakdown — Gyro

| | Q1 | Q2 | Q3 | Q4 | Total drift |
|---|---|---|---|---|---|
| v72 | 24.0 | 26.8 | 30.5 | 33.1 | **+9.1** |
| v71 | 21.6 | 25.7 | 25.5 | 29.2 | +7.6 |

v72 gyro increases monotonically and reaches 33.1 rad/s by Q4 vs v71's 29.2 — **13% higher endpoint instability** despite the same policy.

---

## 5. Before vs After FIRST Recovery Gate

**First recovery fired at t=11.0s** (step 222, 21% into run).

| Metric | Before 1st rec | After 1st rec | Δ |
|---|---|---|---|
| \|roll\| | 6.19° | **6.48°** | **+0.29° ⚠️** |
| gyro | 26.20 | **29.94** | **+3.75 ⚠️** |
| vx | 0.055 m/s | 0.075 m/s | +0.020 |
| sat_frac | 0.497 | 0.506 | +0.009 |

> **The run is measurably worse after the first recovery in v72.** Roll and gyro both increase post-first-recovery and never come back down. This is a stronger degradation signal than v71, where before/after delta was negligible (roll +0.05°, gyro −0.95).

**Comparison v71 before/after first recovery:**

| | v71 bf 1st | v71 af 1st | v71 Δ | v72 bf 1st | v72 af 1st | v72 Δ |
|---|---|---|---|---|---|---|
| \|roll\| | 5.26° | 5.31° | +0.05° | 6.19° | 6.48° | **+0.29°** |
| gyro | 26.60 | 25.65 | −0.95 | 26.20 | 29.94 | **+3.75** |

> In v71 the gyro actually *improved* after the first recovery (−0.95). In v72 it **worsened by +3.75**. This confirms that in v72 the first recovery does not restore full stability — the robot carries some accumulated gait error that the 0.6s recovery window is not enough to reset.

---

## 6. Recovery Gate — Deep Dive

### Episodes

| # | Steps | Wall time | Duration | % into run | Inter-rec |
|---|---|---|---|---|---|
| 1 | 222–241 | 11.0–11.6s | 0.6s | 21% | — |
| 2 | 423–444 | 20.6–21.2s | 0.6s | 40% | **9.0s** |
| 3 | 723–741 | 34.8–35.4s | 0.6s | 67% | **13.6s** ← longest |
| 4 | 886–905 | 42.6–43.2s | 0.6s | 82% | **7.2s** ← shortening |
| 5 | 1067–1085 | 51.4–52.0s | 0.6s | 99% | **8.2s** |

**H1 inter-rec mean: 11.3s → H2 inter-rec mean: 7.7s  (−3.6s, −32%)**

> This is a clear late-run degradation signal — the robot recovers less well in the second half, needing recovery more frequently. Compare:
> - v72: H1=11.3s → H2=7.7s (−3.6s = −32%)
> - v71: H1=10.1s → H2=9.9s (−0.2s = −2%) — nearly flat
> - v70 RUN2: H1=12.7s → H2=10.4s (−2.3s = −18%)
>
> **v72 shows the most severe H2 shortening** of all runs. The run ended with recovery #5 at 99% of its duration — the robot was actively falling when the log closed.

### Per-Recovery Pre/Post Windows (±15 steps)

| # | Pre-rec roll | Pre-rec gyro | Post-rec roll | Post-rec gyro | Δ roll | Δ gyro |
|---|---|---|---|---|---|---|
| [1] t=11.0s | 9.7° | 50.0 | 1.1° | 2.8 | −8.6° | −47.2 |
| [2] t=20.6s | 8.5° | 38.7 | 1.4° | 3.2 | −7.1° | −35.5 |
| [3] t=34.8s | 9.8° | 50.4 | 1.8° | 5.4 | −8.0° | −45.0 |
| [4] t=42.6s | 10.3° | 60.1 | 2.6° | 7.9 | −7.7° | −52.2 |
| [5] t=51.4s | 10.5° | 61.1 | N/A (run ended) | — | — | — |

**Three critical observations:**
1. **Pre-recovery instability is increasing**: gyro 50.0 → 60.1 → 61.1 rad/s. The robot is falling harder each time.
2. **Post-recovery stability is degrading**: post-rec roll rises from 1.1° → 2.6°, gyro from 2.8 → 7.9 rad/s. The 0.6s recovery freeze is becoming less effective at resetting the chassis.
3. **Run ended mid-recovery**: episode #5 ends at 52.0s and the log closes at 52.1s — the robot likely fell and was stopped, cutting the run short.

---

## 7. Velocity Tracking

| | H1 | H2 | Δ | Q1 | Q2 | Q3 | Q4 |
|---|---|---|---|---|---|---|---|
| v72 vx | 0.064 | 0.076 | **+0.012** | 0.062 | 0.066 | 0.071 | 0.081 |
| v71 vx | 0.051 | 0.052 | +0.001 | 0.051 | 0.051 | 0.053 | 0.050 |

- **v72 VE estimates are consistently higher** (0.070 vs 0.051 mean). This likely reflects a genuine difference in gait speed or a VE offset, not better tracking — the policy's velocity command is 0.20 m/s and both runs are far below it.
- **v72 vx drifts upward Q1→Q4** (+0.019 total), unlike v71 which is flat. This is abnormal — as the robot becomes more unstable (rising gyro), the VE may pick up lateral/body oscillation as forward velocity.

---

## 8. Action Saturation

| | H1 | H2 | Δ | Q1 | Q2 | Q3 | Q4 |
|---|---|---|---|---|---|---|---|
| v72 sat | 0.505 | 0.502 | **−0.003** | 0.505 | 0.505 | 0.506 | 0.498 |
| v71 sat | 0.489 | 0.501 | +0.012 | 0.488 | 0.490 | 0.503 | 0.499 |

- v72 sat is flat (H2 − H1 = −0.003) — no saturation-based degradation.
- v72 starts at higher saturation (0.505 vs 0.489) — the policy is working harder from the beginning, likely compensating for the 128mV lower battery voltage.
- `>50% sat steps: 35.8%` vs v71's 35.0% — nearly identical.

---

## 9. Servo PWM Span Health

| ID | Joint | v71 max | v72 max | Δ | v71 mean | v72 mean |
|---|---|---|---|---|---|---|
| 1 | FR_hip | **139** | **118** | **−21 ✅** | 109.9 | 103.1 |
| 2 | FR_thigh | 118 | 134 | +16 ⚠️ | 97.1 | 118.3 |
| 3 | FR_calf | 106 | 128 | +22 ⚠️ | 94.4 | 113.2 |
| 4 | FL_hip | 98 | 107 | +9 | 88.2 | 93.2 |
| 5 | FL_thigh | 110 | 127 | +17 ⚠️ | 99.3 | 115.0 |
| 6 | FL_calf | 107 | 124 | +17 ⚠️ | 98.3 | 111.7 |
| 7 | BR_hip | 123 | 132 | +9 | 93.0 | 100.6 |
| 8 | BR_thigh | 118 | 130 | +12 | 104.9 | 112.6 |
| 9 | BR_calf | 112 | 123 | +11 | 101.0 | 113.1 |
| **10** | **BL_hip** | **87** | **106** | **+19 ✅** | 76.5 | 94.5 |
| 11 | BL_thigh | 116 | 135 | +19 ⚠️ | 105.2 | 123.6 |
| 12 | BL_calf | 120 | 126 | +6 | 106.9 | 116.4 |

**Key servo observations:**

1. **BL_hip (ID10) span jumped 87→106 (+19)** — the persistent weak link is less weak in v72. This is likely because at lower effective Hz, the servos have more time per step to reach their commanded position, reducing the apparent span deficit.
2. **FR_hip (ID1) span dropped 139→118 (−21)** — the over-extending servo is more contained.
3. **Diagonal asymmetry: FR_hip vs BL_hip**: v71 = 139−87 = **52 units**, v72 = 118−106 = **12 units**. A massive 77% improvement in the key asymmetry metric.
4. **All servos are using more range in v72** (mean spans increased 10–25 units across the board). This is consistent with lower battery voltage — servos need to command larger angles to achieve the same joint torque.
5. **Thigh servos (ID2,5,8,11) all increased significantly** — the policy is commanding larger thigh amplitudes, consistent with lower battery torque requiring more angle to produce the same ground force.

---

## 10. Hip Asymmetry & Yaw

| Metric | v71 | v72 |
|---|---|---|
| \|net_yaw\| mean | 0.0293 | **0.0159** ← best yet |
| lat_hip_asym mean | 0.0519 | **0.0505** |

- **v72 walks the straightest** of any run (|net_yaw| = 0.0159). The lower battery voltage or different gait dynamics appears to naturally reduce yaw torque.
- Lateral hip asymmetry is marginally better — consistent with the improved BL_hip/FR_hip span balance.

---

## 11. Is v72 Degrading More Than v71?

| Metric | v71 H1→H2 Δ | v72 H1→H2 Δ | v72 worse? |
|---|---|---|---|
| \|Roll\| | +0.62° | **+1.02°** | **65% worse** |
| Gyro | +3.70 rad/s | **+6.41 rad/s** | **73% worse** |
| vx | +0.001 | +0.012 | Higher drift |
| Sat frac | +0.012 | **−0.003** | Flat (better) |
| Step latency | −0.5ms | +0.4ms | Negligible |
| Inter-rec interval | −0.2s (stable) | **−3.6s (−32%)** | **Far worse** |

**YES — v72 degrades significantly faster and harder than v71, especially in the second half.**

The per-quarter gyro escalation makes this especially clear:

| Quarter | v71 | v72 |
|---|---|---|
| Q1 | 21.6 rad/s | 24.0 rad/s |
| Q2 | 25.7 rad/s | 26.8 rad/s |
| Q3 | 25.5 rad/s | 30.5 rad/s |
| Q4 | 29.2 rad/s | **33.1 rad/s** |

By Q4, v72's gyro is 13% higher than v71's Q4 — and v72's Q4 is only ~40–52s into a run, whereas v71's Q4 was at 57–76s.

---

## 12. Root Cause Analysis — Why v72 is Worse

### Primary cause: Battery voltage −128mV lower

| | v71 | v72 |
|---|---|---|
| Battery | 12051mV | **11923mV** |
| Typical servo torque loss per 100mV | ~2–3% | |
| Estimated torque deficit | — | **~3–4%** |

Lower battery voltage reduces servo stall torque. The policy commands the same PWM, but the joints achieve less torque → the robot has less corrective authority over its body posture → faster instability growth. This explains:
- Higher roll/pitch/gyro from step 1
- More saturation (policy compensates by commanding larger angles)
- Larger servo spans (more angle needed for same force)
- Earlier and more frequent falls

### Secondary cause: ctrl_hz=16 did not take effect

Despite `ctrl_hz=16` in the log header, effective Hz = 20.9. If the node was still running at 20 Hz, the gait dynamics are identical to v71. The intended "16 Hz = fewer impacts per second" fix was not applied.

### Tertiary cause: Accumulated gait instability post-first-recovery

After recovery #1 (t=11.0s), v72's gyro increases by +3.75 rad/s — the robot does not fully recover. By contrast v71's gyro decreased after first recovery (−0.95). The lower battery means the recovery freeze is less effective at resetting body oscillations (less torque → slower passive settling).

---

## 13. Key Findings Summary

| # | Finding | Severity | Implication |
|---|---|---|---|
| 🔴 1 | `ctrl_hz=16` parameter not applied — effective Hz still 20.9 | Critical | Hz reduction fix needs verification on Jetson |
| 🔴 2 | Lower battery (11923 vs 12051mV) → less servo torque → faster fall | Critical | Charge battery fully before next run |
| ⚠️ 3 | H2 inter-rec shortening: 11.3s→7.7s (−32%) — worst of all runs | High | Late-run degradation is real and worsening |
| ⚠️ 4 | Post-first-recovery gyro rises +3.75 vs v71's −0.95 | High | Recovery gate loses effectiveness as battery drops |
| ⚠️ 5 | Pre-recovery gyro trend: 50→60→61 rad/s (each fall harder) | High | Cumulative destabilization — each gait phase noisier |
| ✅ 6 | FR/BL hip diagonal asymmetry: 52 units (v71) → 12 units (v72) | Positive | Likely from servo compliance at lower battery voltage |
| ✅ 7 | Max wall gap halved: 754ms → 324ms (zero 500ms+ stalls) | Positive | Best OS scheduling of any run |
| ✅ 8 | |net_yaw| = 0.0159 — straightest walking yet | Positive | Consistent improvement trend |

---

## 14. Actions Before Next Run

| Priority | Action |
|---|---|
| 🔴 MUST | **Fully charge battery** before next run (target >12.0V) |
| 🔴 MUST | **Verify ctrl_hz on robot:** `rosparam get /pug_rl/ctrl_hz` after launch — must read 16 |
| 🟡 CHECK | Confirm `startup_ramp_steps=32`, `prepos_steps=16` also applied |
| 🟡 WATCH | BL_hip servo (ID10): improved span (106 v72 vs 87 v71) — confirm if mechanical issue is resolving |
| 🟡 CONSIDER | If Hz is confirmed at 16, watch whether roll/gyro degradation rate drops back to v71 levels |
