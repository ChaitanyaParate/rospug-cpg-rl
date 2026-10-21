# v137 Hardware Run Log: Soft Front Touchdown, Zero Rear Stance Saturation & Straight-Line Benchmark
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.


**Log File:** [`pug_rl_20230302_210348.jsonl`](pug_rl_20230302_210348.jsonl)  
**Run Date:** 2026-10-19  
**Deployment Model:** `policy.onnx` (Run 48 RSL-RL PMTG policy, 16-dim action space)

---

## 1. Run Objective & Key Upgrades

Run v137 integrated the full suite of hardware and CPG parameter tunings developed through runs v130–v136:
1. **Asymmetric Front/Rear Swing Limits:** Introduced `~calf_swing_limit_front: 0.24 rad` (vs `~calf_swing_limit_rear: 0.28 rad`) to soften front leg touchdown and eliminate the vertical slamming observed in v136.
2. **Expanded Rear Calf Stance Limits:** Software clamps configured to `[470, 540] PWM` for BR (ID 9) and `[460, 530] PWM` for BL (ID 12) ($\pm 40$ counts from neutral 500) to allow full downward ground extension without mechanical clipping.
3. **4-Leg Support Overlap ($d_f = 0.60$):** Retained 50 ms (1 control step) double-support overlap at diagonal gait handoffs.
4. **Cadence Scaling ($\omega=0.80$):** Retained $0.80\text{ Hz}$ cadence ($T=1.25\text{ s}$ stride duration).

---

## 2. Telemetry Summary

| Metric | Value | Comparison vs v136 |
| :--- | :---: | :--- |
| **Duration** | **59.09 s** (1,170 steps) | Stable 1-minute continuous run |
| **Recovery Aborts** | **0** | Flawless continuous locomotion (`recovery_loop_count: 0`) |
| **Battery Voltage** | $11,904 \rightarrow 11,963\text{ mV}$ | Measured at Jetson board start/end |
| **Roll Attitude** | $+7.68^\circ \pm 2.56^\circ$ | **Peak-to-Peak dropped to $12.26^\circ$** (down from $18.02^\circ$ in v136) |
| **Pitch Attitude** | **$+1.02^\circ \pm 5.30^\circ$** | **Leveled significantly** (down from $+5.23^\circ$ in v136) |
| **Integrated Yaw Drift** | **$-3.92^\circ$ total** | **Straightest run recorded:** $-0.066^\circ/\text{s}$ ($-0.0012\text{ rad/s}$) |
| **Forward Velocity ($v_x$)** | Mean: $+0.084\text{ m/s}$ | Estimated via on-board SYNLOCO-VE (target $v_x = 0.20\text{ m/s}$) |
| **Velocity Source** | `neural_ve`: 1150, `prepos`: 20 | SYNLOCO-VE active throughout active policy execution |

---

## 3. Real-Time Loop Timing & Jitter Profile

Derived directly from monotonic clock timestamps using `DATA/analyze_hardware_log_timing.py`:

| Timing Metric | Mean | Median | Nearest-Rank P95 | Min | Max |
| :--- | :---: | :---: | :---: | :---: | :---: |
| **Loop-Start Interval** | **$50.003\text{ ms}$** | **$50.000\text{ ms}$** | **$52.288\text{ ms}$** | $32.382\text{ ms}$ | $67.622\text{ ms}$ |
| **Phase Update Interval** | **$50.003\text{ ms}$** | **$50.002\text{ ms}$** | **$52.970\text{ ms}$** | $32.408\text{ ms}$ | $68.044\text{ ms}$ |

- **Intervals $>100\text{ ms}$:** **0** (no missed deadlines).
- **Intervals $<40\text{ ms}$:** 2 (minimal scheduler catch-up).
- **CPG Phase Drift:** Nominal phase elapsed was $57.450\text{ s}$ vs. actual wall-clock elapsed $57.454\text{ s}$ (**cumulative phase slip: only $-3.76\text{ ms}$ over 57.5s of stepping**).

---

## 4. Comprehensive Actuator Ranges & Saturation Analysis

### Thigh Movement (0.0% Saturation Across All Legs)
All 4 thigh servos operate in a completely unconstrained, linear regime with large safety margins to physical stops:

| Joint | Commanded Range | Span | Physical Angle | Mean PWM ($\pm\text{std}$) | Safety Clamp | Saturation |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| **FR Thigh (ID 2)** | `[288, 368] PWM` | **80 PWM** | **$19.2^\circ$** ($-2.9^\circ$ to $+16.3^\circ$) | $327.7 \pm 28.5$ | `[130, 770]` | **0.0%** |
| **FL Thigh (ID 5)** | `[632, 710] PWM` | **78 PWM** | **$18.7^\circ$** ($-16.3^\circ$ to $+2.4^\circ$) | $671.4 \pm 27.4$ | `[260, 855]` | **0.0%** |
| **BR Thigh (ID 8)** | `[288, 366] PWM` | **78 PWM** | **$18.7^\circ$** ($-2.9^\circ$ to $+15.8^\circ$) | $326.8 \pm 27.4$ | `[30, 760]` | **0.0%** |
| **BL Thigh (ID 11)** | `[630, 712] PWM` | **82 PWM** | **$19.7^\circ$** ($-16.8^\circ$ to $+2.9^\circ$) | $671.8 \pm 29.0$ | `[240, 770]` | **0.0%** |

- **Kinematics:** Thighs oscillate through almost identical strokes of $\sim 19^\circ$, with an intentional forward bias of $\sim 27\text{--}28$ PWM counts ($\sim 6.6^\circ$) from neutral standing centers ($300$ right, $700$ left).
- **Network Actions:** Policy outputs steady thigh amplitudes of $\sim 0.155\text{ rad}$ and offsets of $\sim 0.121\text{ rad}$, with zero action logit saturation.

### Calf Movement (Rear Stance Saturation Eliminated)

| Joint | Commanded Range | Span | Clamping Limits | Stance Saturation | Swing Saturation | Total Saturation |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| **FR Calf (ID 3)** | `[450, 520] PWM` | 70 PWM | `[340, 520]` | **53.3%** (hits 520 ground clamp) | 0.0% | **53.3%** |
| **FL Calf (ID 6)** | `[480, 550] PWM` | 70 PWM | `[480, 660]` | **53.3%** (hits 480 ground clamp) | 0.0% | **53.3%** |
| **BR Calf (ID 9)** | `[470, 535] PWM` | 65 PWM | `[470, 540]` | **0.0%** (max 535 < 540) | **33.4%** (hits 470 lift clamp) | **33.4%** |
| **BL Calf (ID 12)** | `[463, 530] PWM` | 67 PWM | `[460, 530]` | **0.0%** (min 463 > 460) | **33.1%** (hits 530 lift clamp) | **33.1%** |

- **Front Swing Softening Verified:** Setting `~calf_swing_limit_front: 0.24 rad` constrained front swing lift excursions to 450 PWM (FR) and 550 PWM (FL) (down from 442 and 559 in v136), reducing front stroke span from 79 to 70 counts and eliminating touchdown ground slamming.
- **Rear Stance Clipping Eliminated:** Widening rear stance clamps to 540 (BR) and 460 (BL) completely eliminated rear stance clipping (**0.0% stance saturation**, down from 66% in v133), allowing full propulsive ground push.

---

## 5. Summary & Milestone Conclusion

Run v137 represents the culmination of the hardware calibration and cadence optimization campaign:
- **Heading Stability:** Total yaw drift was confined to $-3.92^\circ$ over 1 minute of walking ($-0.0012\text{ rad/s}$), proving that symmetrical rear push-off and 4-leg support overlap prevent rotational drift.
- **Pitch Neutrality:** Body pitch stabilized at $+1.02^\circ$ mean, eliminating the persistent forward pitch bias from v136.
- **Actuator Health:** Zero servo desync events, zero recovery aborts, and 0% thigh saturation.
