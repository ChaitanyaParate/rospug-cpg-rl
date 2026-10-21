# v136 Hardware Run Log: Duty Factor 0.60 Overlap & Real-Time Timing Baseline
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.


**Log File:** [`pug_rl_20230302_210401.jsonl`](pug_rl_20230302_210401.jsonl)  
**Timing Artifact:** [`../../DATA/v136_timing_summary.json`](../../DATA/v136_timing_summary.json)  
**Run Date:** 2026-10-19  
**Deployment Model:** `policy.onnx` (Run 48 RSL-RL PMTG policy, 16-dim action space)

---

## 1. Run Objective & Motivation

1. **4-Leg Support Duty Factor Overlap ($d_f = 0.60$):** In prior runs, diagonal trot pairs switched with nominal 50% duty factor, meaning support transitioned instantaneously between diagonal pairs. Setting `~trot_duty_factor: 0.60` creates a **50 ms (exactly 1 control step @ 20 Hz)** 4-leg ground contact overlap at each diagonal handoff, providing double-support grounding to prevent tilt.
2. **Reproducible Timing Characterization:** First run with updated microsecond timing instrumentation and disabled policy-loop readback, establishing an authoritative timing baseline for the research paper.
3. **Rear Calf Clamping:** Deployed with rear calf clamps at `[470, 535]` PWM for BR and `[463, 530]` PWM for BL.

---

## 2. Telemetry Summary

| Metric | Value | Notes |
| :--- | :---: | :--- |
| **Duration** | **60.90 s** | 1,206 policy steps @ 20 Hz nominal |
| **Recovery Aborts** | **0** | Flawless continuous locomotion (`recovery_loop_count: 0`) |
| **Battery Voltage** | $11,963 \rightarrow 12,081\text{ mV}$ | Measured at Jetson board start/end |
| **CPG Configuration** | $T = 1.00\text{ s}$, $\omega_\text{scale} = 0.80$, $d_f = 0.60$ | Effective gait cadence: $0.80\text{ Hz}$ ($1.25\text{ s}$) |
| **Roll Attitude** | $+7.74^\circ \pm 2.94^\circ$ | Range: $[-4.37^\circ, +13.66^\circ]$, Peak-to-Peak: $18.02^\circ$ |
| **Pitch Attitude** | $+5.23^\circ \pm 5.36^\circ$ | Range: $[-5.24^\circ, +14.63^\circ]$, Peak-to-Peak: $19.87^\circ$ |
| **Integrated Yaw Drift** | **$-13.17^\circ$ total** | Exceptionally straight: $-0.216^\circ/\text{s}$ ($-0.0038\text{ rad/s}$) |
| **Velocity Source** | `neural_ve`: 1186, `prepos`: 20 | SYNLOCO-VE continuous tracking |

---

## 3. Real-Time Loop Timing & Jitter Profile

Derived directly from monotonic clock timestamps using `DATA/analyze_hardware_log_timing.py`:

| Timing Metric | Mean | Median | Nearest-Rank P95 | Min | Max |
| :--- | :---: | :---: | :---: | :---: | :---: |
| **Loop-Start Interval** | **$50.004\text{ ms}$** | **$49.999\text{ ms}$** | **$52.947\text{ ms}$** | $29.519\text{ ms}$ | $73.422\text{ ms}$ |
| **Phase Update Interval** | **$50.004\text{ ms}$** | **$50.000\text{ ms}$** | **$53.729\text{ ms}$** | $30.664\text{ ms}$ | $73.436\text{ ms}$ |

- **Intervals $>100\text{ ms}$:** **0** (zero real-time deadline collapses).
- **Intervals $<40\text{ ms}$:** 8 (due to ROS rate catch-up scheduling).
- **CPG Phase Drift:** Nominal phase elapsed was $59.250\text{ s}$ vs. actual wall-clock elapsed $59.255\text{ s}$ (**cumulative phase slip: only $-4.9\text{ ms}$ over the entire run**).

---

## 4. Actuator Ranges & Diagnostic Findings

### Thigh Movement (0.0% Saturation)
- **FR Thigh (ID 2):** `[288, 368] PWM` (Span: 80 counts, $19.2^\circ$), Mean: 327.9 PWM
- **FL Thigh (ID 5):** `[632, 710] PWM` (Span: 78 counts, $18.7^\circ$), Mean: 671.3 PWM
- **BR Thigh (ID 8):** `[288, 366] PWM` (Span: 78 counts, $18.7^\circ$), Mean: 326.8 PWM
- **BL Thigh (ID 11):** `[630, 712] PWM` (Span: 82 counts, $19.7^\circ$), Mean: 671.6 PWM
- **Thigh Clamping:** 0.0% saturation; perfect forward bias ($\sim 27$ counts forward from 300/700 neutral).

### Calf Movement & Ground Impact Diagnosis
- **FR Calf (ID 3):** `[442, 520] PWM` (Span: 78 counts)
- **FL Calf (ID 6):** `[480, 559] PWM` (Span: 79 counts)
- **BR Calf (ID 9):** `[470, 535] PWM` (Span: 65 counts)
- **BL Calf (ID 12):** `[463, 530] PWM` (Span: 67 counts)

### Front Leg Slamming Analysis:
While $d_f=0.60$ dramatically smoothed diagonal transitions, telemetry revealed substantial high-frequency vertical acceleration spikes (raw single-sample peak $23.4\text{ m/s}^2$, total acceleration magnitude reaching $27.2\text{ m/s}^2$). 
- **Cause:** Front calves were lifting aggressively during swing phase (reaching 442 PWM on FR and 559 PWM on FL = 58–59 counts above neutral 500) and accelerating downward at $-2.74\text{ rad/s}$ into the ground.
- **Solution Planned for v137:** Introduce asymmetric front swing softening (`~calf_swing_limit_front: 0.24 rad` vs `~calf_swing_limit_rear: 0.28 rad`) to reduce front swing lift amplitude and soften foot touchdown.
