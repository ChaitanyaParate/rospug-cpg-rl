# v70 Hardware Run Logs
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.


**Two runs — best results to date**

| File | Steps | Duration | Recoveries |
|------|-------|----------|-----------|
| `pug_rl_20230302_210100.jsonl` (RUN1) | 908 | **55.1 s** | 4 |
| `pug_rl_20230302_210416.jsonl` (RUN2) | 1443 | **88.5 s** | 7 |

See **`v70_log_analysis.md`** in this directory for the full deep-dive analysis.

---

## Run Configuration

| Parameter | Value |
|-----------|-------|
| Model | `policy.onnx` (v70 — with -3.0 hip penalty) |
| Obs normalisation | ✅ Yes (`obs_stats.npz`, 56-dim) |
| Velocity Estimator | ✅ Yes (`ve_best_scripted.pt`) |
| Control Hz | 30 Hz |
| Actuator τ | 0.04 s |
| Cmd target | vx=0.2 m/s, vy=0, yaw=0 |
| Battery end RUN1 | 12,174 mV |
| Battery end RUN2 | 12,189 mV |

---

## Key Stats at a Glance

| Metric | RUN1 | RUN2 |
|--------|------|------|
| Duration | 55.1s | **88.5s** |
| Recovery events | 4 | 7 |
| Mean recovery interval | **12.8s** | **11.7s** |
| Saturation frac | 0.490 | 0.490 |
| Roll mean | 4.89° | 4.68° |
| Pitch mean | 6.17° | 5.56° |
| Step latency mean | 27.8ms | 31.0ms |
| Max OS stall | 86ms | **644ms** |
| Inference mean | 0.38ms | 0.39ms |
| VelX est mean (VE output) | +0.059 m/s | +0.051 m/s |

---

## Improvements vs v69

- ✅ Saturation reduced: **67% → 49%** (hip penalty working)
- ✅ Hip |signed| reduced: **0.086 → 0.050** (42% less hip excursion)
- ✅ Roll stability improved: **6.62° → 4.68–4.89°**
- ✅ Recovery interval extended: **10.4s → 11.7–12.8s** (~20% longer)
- ✅ Velocity Estimator active (real body velocity feedback, not nav filter)

---

## Known Issues

- **Servo #10 (RB Hip)** consistently has 10–15% lower PWM span than other hip servos (max 82–92 vs 97–124). Inspect mechanically.
- **Late-run recovery interval shortening in RUN2**: 12.5s → 8.6s by the end. Likely caused by the 644ms OS stall and gyro-threshold false positives.
- **Gyro-triggered false positives**: Events with roll<5°, pitch<10° but gyro>70 rad/s are probably step-cycle peaks, not real falls. Consider raising gyro threshold to ~85 rad/s.

---

## Full Analysis

See [`v70_log_analysis.md`](v70_log_analysis.md) for:
- First half vs second half comparison (all metrics)
- Before/after recovery for every event
- Quarter-by-quarter trend tables
- Per-servo PWM span health
- Root cause analysis
- Recommendations
