# v135 Hardware Run Logs: Cadence Frequency Comparison ($\omega=0.8$ vs $\omega=1.0$)
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.


**Log Files:**
1. [`omega_0.8.jsonl`](omega_0.8.jsonl) ($\omega_\text{scale} = 0.80$, effective $T = 1.25\text{ s}$, $f = 0.80\text{ Hz}$)
2. [`omega_1.0.jsonl`](omega_1.0.jsonl) ($\omega_\text{scale} = 1.00$, effective $T = 1.00\text{ s}$, $f = 1.00\text{ Hz}$)

**Run Date:** 2026-10-19  
**Deployment Model:** `policy.onnx` (Run 48 RSL-RL PMTG policy, 16-dim action space)

---

## 1. Run Objective & Motivation

Following run v134, this experiment executed a direct, back-to-back frequency sweep to characterize how CPG cadence affects body oscillations, footfall impact, and directional drift. 
- In both runs, rear calf ground-extension clamps were relaxed further to **540 PWM** (BR ID 9) and **460 PWM** (BL ID 12) ($\pm 40$ counts from neutral 500) to test if rear stance clipping could be fully removed.

---

## 2. Comparative Telemetry Summary

| Metric | Run 1: $\omega = 0.80$ (`omega_0.8.jsonl`) | Run 2: $\omega = 1.00$ (`omega_1.0.jsonl`) | Winner / Finding |
| :--- | :---: | :---: | :--- |
| **Duration** | **65.26 s** (1,293 steps) | **39.93 s** (787 steps) | $\omega=0.8$ achieved longer continuous run |
| **Recovery Aborts** | **0** | **0** | Both runs completed without falls |
| **Stride Frequency** | **$0.80\text{ Hz}$** ($T = 1.25\text{ s}$) | **$1.00\text{ Hz}$** ($T = 1.00\text{ s}$) | Parameterized via `~cpg_omega_scale` |
| **Roll Mean ($\pm\text{std}$)** | $+6.10^\circ \pm 3.01^\circ$ | $+6.85^\circ \pm 3.14^\circ$ | $\omega=0.8$ reduced lateral roll bias |
| **Roll Peak-to-Peak** | **$13.53^\circ$** | **$14.32^\circ$** | $\omega=0.8$ has tighter lateral oscillation |
| **Pitch Mean ($\pm\text{std}$)** | $+1.11^\circ \pm 4.95^\circ$ | $+1.27^\circ \pm 4.64^\circ$ | Both runs maintained flat body pitch |
| **Pitch Peak-to-Peak** | $20.69^\circ$ | $20.42^\circ$ | Similar sagittal swing dynamics |
| **Integrated Yaw Drift** | **$-17.89^\circ$ total** | **$-105.75^\circ$ total** | **$\omega=0.8$ maintained straight path** |
| **Yaw Drift Rate** | **$-0.274^\circ/\text{s}$ ($-0.0048\text{ rad/s}$)** | **$-2.648^\circ/\text{s}$ ($-0.0462\text{ rad/s}$)** | **$\omega=0.8$ had 10× lower heading drift** |

---

## 3. Actuator Ranges & Clamping Under Relaxed [460, 540] Rear Limits

| Leg & Joint | $\omega = 0.80$ PWM Range (Span) | $\omega = 1.00$ PWM Range (Span) | Clamping Behavior |
| :--- | :---: | :---: | :--- |
| **FR Thigh (ID 2)** | `[288, 369]` (81 counts) | `[288, 369]` (81 counts) | 0.0% saturation; ~19° stroke |
| **FL Thigh (ID 5)** | `[632, 710]` (78 counts) | `[631, 711]` (80 counts) | 0.0% saturation; ~19° stroke |
| **BR Thigh (ID 8)** | `[288, 366]` (78 counts) | `[287, 367]` (80 counts) | 0.0% saturation; ~19° stroke |
| **BL Thigh (ID 11)** | `[629, 712]` (83 counts) | `[629, 713]` (84 counts) | 0.0% saturation; ~20° stroke |
| **FR Calf (ID 3)** | `[442, 520]` (78 counts) | `[442, 520]` (78 counts) | Stance clamp 520 saturated during support |
| **FL Calf (ID 6)** | `[480, 559]` (79 counts) | `[480, 559]` (79 counts) | Stance clamp 480 saturated during support |
| **BR Calf (ID 9)** | `[470, 540]` (70 counts) | `[470, 540]` (70 counts) | **Reached 540 PWM ceiling** |
| **BL Calf (ID 12)** | `[460, 530]` (70 counts) | `[460, 530]` (70 counts) | **Reached 460 PWM floor** |

---

## 4. Key Conclusions & Next Iteration

1. **Cadence Trade-off:** While 1.00s base cadence prevented 2-leg diagonal tilt, running at unscaled $\omega=1.00$ ($1.00\text{ Hz}$) caused significant lateral turning drift ($-2.65^\circ/\text{s}$). Scaling by $\omega=0.80$ ($0.80\text{ Hz}$, $T=1.25\text{ s}$) suppressed yaw turning rate by nearly an order of magnitude ($-0.27^\circ/\text{s}$) while retaining sufficient speed to avoid diagonal toppling.
2. **Transition Overlap Need:** In both runs, diagonal leg pairs switched instantaneously at the nominal duty factor, creating small foot-ground impact shocks. This motivated introducing an intentional 4-leg support transition overlap via `~trot_duty_factor: 0.60` in run v136.
