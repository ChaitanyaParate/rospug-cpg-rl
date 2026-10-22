# v140 Hardware Run Log: Movement Range, Saturation Benchmark & Knee Strike Mitigation
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.

**Log File:** [`pug_rl_20230302_210444.jsonl`](pug_rl_20230302_210444.jsonl)  
**Run Date:** 2026-10-22  
**Deployment Model:** `policy.onnx` (`SHA256: 98020dc35422275e0883464ff7e13acba67fdb261c20f1cd2bfdde3e5e3d2232`)  
**Velocity Estimator:** `ve_best_scripted.onnx`  
**Configuration:** `calf_swing_limit_rear: 0.14`, `k_roll: 0.08`, `cpg_omega_scale: 0.80`, `trot_duty_factor: 0.60`

---

## 1. Run Telemetry Overview

| Metric | v140 Value | Comparison vs v139 / v138 |
| :--- | :---: | :--- |
| **Duration** | **29.30 s** (587 steps) | Continuous steady walking |
| **Recovery Aborts** | **0** | Clean run with 0 fall recoveries |
| **Forward Velocity ($v_x$)** | **$+0.184\text{ m/s} \pm 0.27$** | Excellent tracking of $0.20\text{ m/s}$ command |
| **Lateral Velocity ($v_y$)** | $+0.0014\text{ m/s}$ | Zero lateral slide |
| **Roll Attitude** | $+7.36^\circ \pm 3.33^\circ$ | Rightward chassis lean under $k_\text{roll}=0.08$ |
| **Pitch Attitude** | $+0.43^\circ \pm 5.02^\circ$ | Level pitch trim |
| **Yaw Rate (Gyro Z)** | **$+0.0228\text{ rad/s}$ ($+1.31^\circ/\text{s}$)** | Left drift reduced vs v138 ($+1.48^\circ/\text{s}$) |
| **Net Integrated Yaw** | **$+38.39^\circ$ left** | Turning left (sweet spot identified at $k_\text{roll} = 0.12$) |
| **Knee Ground Slamming** | **Mitigated** | Rear lift cleanly bounded to 470/530 PWM |

---

## 2. Actuator Movement Ranges & Saturation Profile

| Servo ID | Joint Name | Commanded PWM Range | Span (PWM) | Span (Deg) | Mean ± Std PWM | Physical / Safety Clamp | Low Saturation % | High Saturation % | Total Saturation % |
| :---: | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **ID 1** | **FR Hip** | `[499, 506]` | **7** | **1.7°** | $502.5 \pm 1.5$ | `[440, 655]` | 0.0% | 0.0% | **0.0%** |
| **ID 2** | **FR Thigh** | `[283, 377]` | **94** | **22.6°** | $324.6 \pm 31.4$ | `[130, 770]` | 0.0% | 0.0% | **0.0%** |
| **ID 3** | **FR Calf** | `[450, 531]` | **81** | **19.4°** | $499.1 \pm 36.0$ | `[340, 690]` | 0.0% | 0.0% | **0.0%** |
| **ID 4** | **FL Hip** | `[498, 507]` | **9** | **2.2°** | $502.3 \pm 2.0$ | `[325, 550]` | 0.0% | 0.0% | **0.0%** |
| **ID 5** | **FL Thigh** | `[631, 738]` | **107** | **25.7°** | $682.3 \pm 36.4$ | `[260, 855]` | 0.0% | 0.0% | **0.0%** |
| **ID 6** | **FL Calf** | `[467, 550]` | **83** | **19.9°** | $499.1 \pm 36.9$ | `[370, 660]` | 0.0% | 0.0% | **0.0%** |
| **ID 7** | **BR Hip** | `[494, 500]` | **6** | **1.4°** | $497.1 \pm 1.3$ | `[330, 550]` | 0.0% | 0.0% | **0.0%** |
| **ID 8** | **BR Thigh** | `[261, 368]` | **107** | **25.7°** | $316.8 \pm 36.5$ | `[ 30, 760]` | 0.0% | 0.0% | **0.0%** |
| **ID 9** | **BR Calf** | `[470, 535]` | **65** | **15.6°** | $508.2 \pm 29.5$ | `[470, 650]` | **30.7%** (lift clamp) | 0.0% (stance free) | **30.7%** |
| **ID 10** | **BL Hip** | `[495, 501]` | **6** | **1.4°** | $497.6 \pm 1.3$ | `[465, 655]` | 0.0% | 0.0% | **0.0%** |
| **ID 11** | **BL Thigh** | `[622, 717]` | **95** | **22.8°** | $674.7 \pm 31.8$ | `[240, 770]` | 0.0% | 0.0% | **0.0%** |
| **ID 12** | **BL Calf** | `[463, 530]` | **67** | **16.1°** | $491.4 \pm 30.6$ | `[355, 530]` | 0.0% (stance free) | **31.9%** (lift clamp) | **31.9%** |

---

## 3. Key Observations & Findings

1. **Front Calves Stance Saturation Eliminated (0.0% vs 52% in v138):**
   - In v138, FR calf was clamped to 520 (saturated 51.7%) and FL calf was clamped to 480 (saturated 52.5%).
   - In v140, with front clamps set to `[340, 690]` and `[370, 660]`, the front calves reached 531 and 467 PWM with **0.0% saturation**.
2. **Rear Knee Slamming Eliminated via Swing Lift Ceiling:**
   - In v139, when unconstrained, BR calf plunged to 439 PWM and BL calf rose to 561 PWM, pulling feet acute and slamming knees on the floor.
   - In v140, BR calf was safely bounded at 470 and BL calf at 530 (saturating 30.7% and 31.9% only during the top of the swing phase). This preserved knee ground clearance.
   - Ground push-off (stance) remained 100% free with 0% saturation.
3. **Thigh and Hip Actuation:**
   - All 4 thighs operated through 22.6°–25.7° stroke with large safety margins to limits (0% saturation).
   - Hips operated smoothly through ±1.4°–2.2° with 0% saturation.
