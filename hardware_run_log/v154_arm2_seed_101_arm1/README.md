# Hardware Run Log: v154 (Phase 2 Retrained Policy — Arm 1 Baseline Control)

> **File:** `pug_rl_20230302_210129.jsonl`  
> **Date:** 2023-03-02 21:01:29 UTC (Local Hardware Clock)  
> **Duration:** 30.35 seconds (608 policy steps @ 20.03 Hz)  
> **Battery Voltage (Start):** 12,267 mV (12.27 V)  
> **Training Run / Model:** `2026-10-28_01-29-09_arm1_nominal_baseline_seed_101` (RSL-RL final reward: 913.13)  
> **Actuator State Observer:** `nominal_1st_order` ($\tau = 40\text{ ms}$, continuous LPF)  
> **Simulation Plant Delay Mode:** `nominal_delay` ($16.5\text{--}40.0\text{ ms}$ continuous sub-step interpolation)  
> **Command:** $\mathbf{v}^* = [0.20\text{ m/s}, 0.0, 0.0]$, `ctrl_hz = 20`, `trot_period_s = 1.25`, `duty_factor = 0.60`  

---

## 1. Executive Summary & Core Findings

Run **v154** is the hardware benchmark deployment of **Arm 1 (Nominal Baseline Control)** from the RSS 2027 Phase 2 retraining campaign (Seed 101).

Arm 1 represents the standard baseline without explicit plant latency matching or high-order observer calibration. The policy was trained in Isaac Lab with nominal delay randomization ($16.5\text{--}40.0\text{ ms}$) and deployed on physical hardware using the nominal 1st-order software observer ($\tau = 40\text{ ms}$).

### Key Performance Highlights:
* **Smooth, Level Locomotion:** Pitch stayed remarkably level at $-0.49^\circ \pm 1.85^\circ$ with a gentle mean roll of $+4.26^\circ \pm 1.82^\circ$.
* **Low Heading Oscillation:** Gyro Z oscillation amplitude at the stride impact frequency ($1.61\text{ Hz}$, 2 steps/stride @ 0.8 Hz) was tightly bounded at **$45.87$**.
* **High Diagonal Symmetry:** Thigh diagonal asymmetry error between support pairs was pristine at **$0.039^\circ$** ($0.0007\text{ rad}$).
* **Smooth Policy Actions:** Step-to-step raw action jitter $\lVert\Delta a_k\rVert$ averaged **$0.1066$**, with maximum hip deviations capped at $0.047\text{ rad}$.
* **Zero Recovery Triggers:** 0 safety recoveries across all 608 control steps.

---

## 2. Telemetry Diagnostics & Metrics Summary

| Metric | Value | Reference / Notes |
| :--- | :---: | :--- |
| **Total Policy Steps** | **608** | Clean 20 Hz loop across 30.35 s |
| **Effective Loop Rate** | **20.03 Hz** | $\Delta t_\text{mean} = 50.0\text{ ms}$, $\Delta t_\text{max} = 67.2\text{ ms}$ |
| **Forward Velocity Estimate ($\hat{v}_x$)** | **0.193 m/s** | Target 0.20 m/s (96.5% tracking) |
| **Roll Attitude ($\mu \pm \sigma$)** | **$+4.26^\circ \pm 1.82^\circ$** | Steady rightward bias, $[-0.30^\circ, +7.96^\circ]$ |
| **Pitch Attitude ($\mu \pm \sigma$)** | **$-0.49^\circ \pm 1.85^\circ$** | Near-zero sagittal tilt, $[-5.06^\circ, +3.79^\circ]$ |
| **Angular Velocity RMS ($g_x, g_y, g_z$)** | **$0.287, 0.313, 0.287\text{ rad/s}$** | Balanced spatial rotational energy |
| **Gyro Z FFT Peak @ 1.61 Hz** | **45.87** | Yaw impact resonance during trot |
| **Action Jitter (Mean $\lVert\Delta a_k\rVert$)** | **0.1066** | Policy smoothness metric |
| **Hip Signed Action ($\mu_{|\cdot|}, \max$)** | **$0.014\text{ rad}, 0.047\text{ rad}$** | Symmetric, tight lateral leg strokes |
| **Thigh Amplitude ($\mu \pm \sigma$)** | **$0.188 \pm 0.012\text{ rad}$** | Consistent stride depth |
| **Calf Amplitude ($\mu$)** | **$0.390\text{ rad}$** | $[0.347, 0.437\text{ rad}]$ dynamic range |
| **Thigh Diagonal Asymmetry** | **$0.039^\circ$** | $\lVertLF - RB\rVert$ and $\lVertLB - RF\rVert$ |
| **Mean PWM Delta per Step** | **4.49 ticks** | Maximum single-step delta: 24.0 ticks |
| **Severe Foot Shocks ($>15\text{ m/s}^2$)** | **6 events** | Peak linear shock: $16.89\text{ m/s}^2$ |

---

## 3. Subsystem Breakdown

### 3.1 Hip Symmetry & Heading Stability
The policy outputs for lateral hip modulation were well-balanced across all four joints:
* `FL_hip` (ID 4): $\mu = +0.016\text{ rad}$ ($\sigma = 0.014\text{ rad}$)
* `FR_hip` (ID 1): $\mu = +0.017\text{ rad}$ ($\sigma = 0.013\text{ rad}$)
* `BL_hip` (ID 10): $\mu = +0.008\text{ rad}$ ($\sigma = 0.007\text{ rad}$)
* `BR_hip` (ID 7): $\mu = +0.012\text{ rad}$ ($\sigma = 0.008\text{ rad}$)

Net hip yaw authority $(\text{hip}_{LF} + \text{hip}_{LB}) - (\text{hip}_{RF} + \text{hip}_{RB})$ remained smooth without high-frequency cycling or lateral over-corrections.

### 3.2 Gait Mechanics & Foot Clearance
* Front calves commanded mean amplitudes of $0.418\text{ rad}$, providing ample toe clearance during swing.
* Rear calves operated at $0.362\text{ rad}$ mean amplitude, preventing rear knee dragging.
* Thigh offsets hovered at $+0.092\text{ rad}$, ensuring steady pitch trim.

---

## 4. Methodological Significance for RSS 2027

Run **v154** establishes the empirical baseline against which latency-mitigation treatments (Arm 3, Arm 4, Arm 5) are compared. The 1st-order observer exhibits zero phase overshoot and prompt velocity feedback, providing an inherently stable baseline on physical hardware despite unmodeled physical delay.
