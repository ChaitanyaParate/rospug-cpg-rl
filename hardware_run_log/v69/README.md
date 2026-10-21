# v69 Hardware Run Log
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.


**Log file:** `pug_rl_20230302_210215.jsonl`

---

## Run Configuration

| Parameter | Value |
|-----------|-------|
| Model | `policy.onnx` (pre-VE, no obs normalisation) |
| Control Hz | 30 Hz |
| Actuator τ | 0.04 s |
| Cmd target | vx=0.2 m/s, vy=0, yaw=0 |
| Neutral offsets | all zeros (no bias compensation) |
| Sim | false (real hardware) |
| Battery start | 12,026 mV |
| Battery end | 12,066 mV |

---

## Run Statistics

| Metric | Value |
|--------|-------|
| Total steps | **1,577** |
| Duration | **66.9 s** |
| Recovery events | **6** |
| Mean interval between recoveries | **10.4 s** |
| Shortest interval | **5.0 s** (events #5→#6) |
| Step latency mean | 11.4 ms |
| Step latency p95 | 17.6 ms |
| Step latency max | **637 ms** (single OS stall) |
| Inference mean | 1.10 ms |
| Inference max | **612 ms** (same stall event) |
| Loop stalls (>67ms) | 19 |

> **Note:** v69 runs without obs normalisation — `vel_est` reflects the ROS navigation filter (or IMU integration), not the Velocity Estimator. Confirmed by vel_est mean = +0.182 m/s ≈ cmd, and vel tracking error = 0.000.

---

## IMU & Stability

| Metric | Full Run | First Half (0–33s) | Second Half (33–67s) |
|--------|----------|--------------------|----------------------|
| Roll mean | 6.62° | 6.91° | **6.32°** ↓ improving |
| Roll p95 | 19.3° | 22.0° | 18.7° |
| Roll max | 48.0° | 48.0° | 44.5° |
| Pitch mean | 6.75° | 7.23° | **6.28°** ↓ improving |
| Pitch p95 | 21.3° | 22.1° | 20.4° |
| Pitch max | 55.0° | 55.0° | 41.7° |
| Gyro rad/s mean | 32.5 | 35.0 | **29.9** ↓ improving |

v69 shows the **opposite of degradation** — roll, pitch and gyro are *lower* in the second half. The robot settles into a steadier gait after initial perturbations.

---

## Policy / Action Behavior

| Metric | Value |
|--------|-------|
| Saturation frac mean | **0.670** (67%) |
| Saturation frac max | 1.000 |
| Thigh amp mean | 0.177 |
| Calf amp mean | 0.497 |
| Hip |signed| mean | 0.086 |
| Hip |signed| max | 0.152 |

> v69 vs v70: Saturation is 67% here vs 49% in v70. The v70 model (trained with the -3.0 hip penalty) produces more moderate, efficient joint commands. v69 pushes harder against its saturation limits.

---

## Recovery Events

| Event | Step | Wall time | Interval | Duration | Trigger |
|-------|------|-----------|----------|----------|---------|
| #1 | 214 | 9.2s | 9.2s (first) | 18 steps / 0.6s | roll=48°, pitch=15°, gyro=91 rad/s |
| #2 | 620 | 26.1s | **16.4s** | 21 steps / 0.7s | roll=32°, pitch=55°, gyro=136 rad/s |
| #3 | 859 | 36.4s | 9.6s | 19 steps / 0.6s | roll=9°, pitch=39°, gyro=20 rad/s |
| #4 | 1104 | 46.5s | 9.6s | 18 steps / 0.6s | roll=43°, pitch=7°, gyro=66 rad/s |
| #5 | 1414 | 59.5s | 12.4s | 18 steps / 0.6s | roll=11°, pitch=42°, gyro=37 rad/s |
| #6 | 1544 | 65.0s | **5.0s** ⚠ | 18 steps / 0.6s | roll=2°, pitch=36°, gyro=39 rad/s |

Mean interval: **10.4s** · Min: **5.0s** · Max: **16.4s**

Recovery #3 (gyro=20 rad/s, roll=9°) and #6 (roll=2°, gyro=39 rad/s) triggered at mild angles — likely gyro-threshold false positives from the step-cycle peak.

---

## Quarter-by-Quarter Trend

| Quarter | Wall time | Recovery% | Gyro (rad/s) | Step lat (ms) | SatFrac | VelX (m/s) |
|---------|-----------|-----------|-------------|--------------|---------|-----------|
| Q1 | 0–17s | 4.6% | 28.1 | 10.7 | 0.660 | +0.179 |
| Q2 | 17–33s | 5.3% | 41.9 | 10.3 | 0.673 | +0.190 |
| Q3 | 33–50s | **9.4%** ⚠ | 30.7 | 11.4 | 0.664 | +0.178 |
| Q4 | 50–67s | **9.1%** | 29.2 | 13.3 | 0.685 | +0.182 |

Step latency slowly increases (10.7→13.3ms) — minor Jetson thermal warm-up. Recovery% stabilises around 9% in Q3–Q4 (4 of 6 recoveries land there).

---

## Servo Health — PWM Span

| Servo | Role | Q1 | Q2 | Q3 | Q4 | Max | Note |
|-------|------|----|----|----|----|-----|------|
| #1 | LF Hip | 77 | 130 | 140 | 140 | 140 | ✅ |
| #4 | LB Hip | 77 | 114 | 119 | 119 | 119 | ✅ |
| #7 | RF Hip | 73 | 121 | 131 | 131 | 131 | ✅ |
| #10 | RB Hip | 67 | 104 | 115 | 115 | 115 | ✅ |
| #2 | LF Calf | 78 | 120 | 129 | 129 | 129 | ✅ |
| #5 | LB Calf | 65 | 110 | 123 | 123 | 123 | ✅ |
| **#8** | **RF Calf** | 49 | 82 | 92 | 92 | **92** | ⚠ lowest |
| #11 | RB Calf | 74 | 117 | 129 | 129 | 129 | ✅ |
| #3 | LF Thigh | 72 | 111 | 122 | 122 | 122 | ✅ |
| #6 | LB Thigh | 65 | 104 | 119 | 119 | 119 | ✅ |
| #9 | RF Thigh | 68 | 105 | 116 | 116 | 116 | ✅ |
| #12 | RB Thigh | 77 | 115 | 123 | 123 | 123 | ✅ |

**Servo #8 (RF Calf)** has the lowest span (max 92 vs 119–140 for peers). Note: in v70 it was **Servo #10 (RB Hip)** that was the weak link. Both RF-side servos across both versions deserve a mechanical inspection.

---

## v69 vs v70 Comparison

| Metric | v69 | v70 RUN1 | v70 RUN2 |
|--------|-----|----------|----------|
| Duration | 66.9s | 55.1s | 88.5s |
| Recovery events | 6 | 4 | 7 |
| Mean recovery interval | 10.4s | 12.8s | 11.7s |
| Saturation frac | **0.670** | 0.490 | 0.490 |
| Hip |signed| mean | **0.086** | 0.050 | 0.052 |
| Step latency mean | **11.4ms** | 27.8ms | 31.0ms |
| VelX est mean | +0.182 m/s | +0.059 m/s | +0.051 m/s |
| Obs normalisation | ❌ No | ✅ Yes (VE) | ✅ Yes (VE) |
| Roll mean | 6.62° | 4.89° | 4.68° |
| Pitch mean | 6.75° | 6.17° | 5.56° |

**Key takeaways:**

1. **Step latency 2.5× faster in v69 (11ms vs 27–31ms)** — v69 likely ran without the full VE inference pipeline.
2. **Saturation 67% → 49%**: The v70 hip penalty (`-3.0`) successfully drove the policy toward softer joint commands. Clear win.
3. **Hip mean 0.086 → 0.050**: v70 uses ~42% less hip extension/retraction — explains the more stable trot.
4. **Roll mean better in v70 (4.7° vs 6.6°)**: The hip penalty produces a more stable, less laterally oscillating gait.
5. **VelX not directly comparable**: v69 vel_est = nav filter output (≈ cmd). v70 vel_est = VE output (actual body oscillation, ~0.05m/s mean).
6. **Recovery interval**: v69 averages 10.4s vs 11.7–12.8s in v70. v70 stays stable ~20% longer between recoveries.

---

## Summary

v69 was a solid run (66.9s, 6 recoveries, all servos healthy except #8 RF Calf) that served as the baseline for v70 development. The transition from v69 → v70 shows clear measurable improvements from the hip penalty training: lower saturation, smaller hip amplitudes, better roll stability, and longer recovery-free intervals.
