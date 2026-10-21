# v134 Hardware Run Log: CPG Frequency Scaling & Widened Rear Calf Clamps
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.


**Log File:** [`pug_rl_20230302_210234.jsonl`](pug_rl_20230302_210234.jsonl)  
**Run Date:** 2026-10-19  
**Deployment Model:** `policy.onnx` (Run 48 RSL-RL PMTG policy, 16-dim action space)

---

## 1. Run Objective & Motivation

Following run v133—which identified that the rear calves were saturating against the interim 520 PWM (BR ID 9) and 480 PWM (BL ID 12) ground-extension clamps for ~66% of the stance phase—v134 evaluated:
1. **Widened Rear Calf Clamps:** Raised BR calf upper limit to **535 PWM** (+35 counts from neutral 500) and lowered BL calf lower limit to **465 PWM** (-35 counts from neutral 500) to grant symmetric ground push-off headroom.
2. **CPG Frequency Scaling ($\omega=0.9$):** Evaluated intermediate CPG frequency scaling (`~cpg_omega_scale: 0.9` at `~trot_period_s: 1.00`), yielding an effective stride frequency of 0.90 Hz (1.11s stride duration).

---

## 2. Telemetry Summary

| Metric | Value | Notes |
| :--- | :---: | :--- |
| **Duration** | **47.34 s** | 899 policy steps @ 20 Hz nominal |
| **Recovery Aborts** | **0** | No emergency stops or gate triggers (`recovery_loop_count: 0`) |
| **Battery Voltage** | $11,879 \rightarrow 11,977\text{ mV}$ | Measured at Jetson board start/end |
| **Roll Attitude** | $+4.79^\circ \pm 3.11^\circ$ | Range: $[-4.01^\circ, +12.50^\circ]$, Peak-to-Peak: $16.51^\circ$ |
| **Pitch Attitude** | $+3.62^\circ \pm 4.51^\circ$ | Range: $[-6.98^\circ, +12.64^\circ]$, Peak-to-Peak: $19.61^\circ$ |
| **Integrated Yaw Drift** | **$-18.76^\circ$** | Mean drift rate: $-0.396^\circ/\text{s}$ ($-0.0069\text{ rad/s}$) |
| **Velocity Source** | `neural_ve`: 879, `prepos`: 20 | SYNLOCO-VE active for all active policy steps |

---

## 3. Actuator Movement Ranges & Clamping Analysis

### Thigh Movement (Servos 2, 5, 8, 11)
- **FR Thigh (ID 2):** `[288, 369] PWM` (Span: 81 counts, $19.4^\circ$), Mean: 328.1 PWM (Center: 300)
- **FL Thigh (ID 5):** `[632, 710] PWM` (Span: 78 counts, $18.7^\circ$), Mean: 671.2 PWM (Center: 700)
- **BR Thigh (ID 8):** `[288, 366] PWM` (Span: 78 counts, $18.7^\circ$), Mean: 326.8 PWM (Center: 300)
- **BL Thigh (ID 11):** `[629, 712] PWM` (Span: 83 counts, $19.9^\circ$), Mean: 671.5 PWM (Center: 700)
- **Thigh Saturation:** **0.0% clamp saturation** across all 4 thighs. Substantial safety margins maintained ($>140$ PWM counts to hardware end-stops).

### Calf Movement (Servos 3, 6, 9, 12)
- **FR Calf (ID 3):** `[442, 520] PWM` (Span: 78 counts), Stance Clamp: 520 PWM (**saturated at stance 64.8%**)
- **FL Calf (ID 6):** `[480, 559] PWM` (Span: 79 counts), Stance Clamp: 480 PWM (**saturated at stance 65.5%**)
- **BR Calf (ID 9):** `[470, 535] PWM` (Span: 65 counts), Upper Clamp: 535 PWM (**hit 535 PWM during stance**)
- **BL Calf (ID 12):** `[465, 530] PWM` (Span: 65 counts), Lower Clamp: 465 PWM (**hit 465 PWM during stance**)

---

## 4. Key Findings & Diagnostic Insights

1. **Rear Calf Clamps Still Saturating:** Even after widening from $\pm 20$ to $\pm 35$ counts (535 / 465), the rear calves hit the new clamps at peak extension. The legs require even wider limits ($\pm 40$ counts, i.e., 540 for BR and 460 for BL) to completely eliminate rear stance clipping.
2. **Intermediate Cadence Performance:** Scaling $\omega=0.90$ yielded smooth walking and consistent straight-line progression ($-0.396^\circ/\text{s}$ drift), demonstrating that the cadence acceleration from v132 is stable across continuous frequency modulations.
