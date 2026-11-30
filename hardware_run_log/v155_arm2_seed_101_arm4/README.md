# Hardware Run Log: v155 (Phase 2 Retrained Policy — Arm 4 Fully Matched Treatment)

> **File:** `pug_rl_20230302_210119.jsonl`  
> **Date:** 2023-03-02 21:01:19 UTC (Local Hardware Clock)  
> **Duration:** 30.96 seconds (608 policy steps @ 19.64 Hz)  
> **Battery Voltage (Start):** 12,130 mV (12.13 V)  
> **Training Run / Model:** `2026-10-27_23-28-57_arm4_fully_matched_treatment_seed_101` (RSL-RL final reward: 1005.30 — highest among all Phase 2 arms)  
> **Actuator State Observer:** `calibrated_2nd_order` ($\omega_n = 22.492\text{ rad/s}$, $\zeta = 0.889$, bilinear/Tustin discretization)  
> **Simulation Plant Delay Mode:** `matched_50ms` (exact 1-control-step transport delay matching Step 0 hardware measurement)  
> **Command:** $\mathbf{v}^* = [0.20\text{ m/s}, 0.0, 0.0]$, `ctrl_hz = 20`, `trot_period_s = 1.25`, `duty_factor = 0.60`  

---

## 1. Executive Summary & Core Findings

Run **v155** deployed **Arm 4 (Fully Matched Treatment)** from the RSS 2027 Phase 2 campaign (Seed 101). 

Arm 4 incorporates both proposed sim-to-real mitigations:
1. **Physical Plant Delay Matching:** A discrete 50 ms (1 control step) transport delay in the Isaac Lab simulation environment, grounded in the Step 0 duration sweep empirical measurements.
2. **High-Order Actuator Dynamics:** A calibrated second-order LTI joint state observer ($\omega_n = 22.492\text{ rad/s}$, $\zeta = 0.889$) replacing the nominal 1st-order filter.

### The Sim-to-Real Divergence:
In Isaac Lab simulation, Arm 4 achieved the **highest reward of all Phase 2 training runs** ($1005.30$ vs $913.13$ for Arm 1 baseline). However, on physical hardware, **v155 was qualitatively and quantitatively inferior to v154 (Arm 1 baseline)**:

* **Severe Body Yaw Waddling:** Gyro Z oscillation amplitude at the stride impact frequency ($1.61\text{ Hz}$) increased by **+82.9%** ($45.87 \to 83.89$), resulting in pronounced periodic heading wobble.
* **Increased Rotational Energy:** Gyro Z RMS rate increased by **+14.7%** ($0.287\text{ rad/s} \to 0.330\text{ rad/s}$).
* **Elevated Action Chatter:** Step-to-step raw policy action jitter $\lVert\Delta a_k\rVert$ increased by **+18.3%** ($0.1066 \to 0.1261$).
* **Aggressive Hip Hunting:** Peak hip corrective stroke nearly doubled to **$0.086\text{ rad}$** (vs $0.047\text{ rad}$ in v154), with the Right-Front hip showing twice the variance ($\sigma = 0.026\text{ rad}$ vs $0.013\text{ rad}$).
* **Degraded Gait Symmetry:** Thigh diagonal asymmetry error worsened by **+60.1%** ($0.039^\circ \to 0.063^\circ$).

---

## 2. Comparative Metrics Table: v154 (Arm 1) vs v155 (Arm 4)

| Metric | v154 (Arm 1: Baseline) | v155 (Arm 4: Treatment) | Relative Delta | Physical Consequence |
| :--- | :---: | :---: | :---: | :--- |
| **Simulated Training Reward** | 913.13 | **1005.30** | **+10.1%** | Arm 4 appeared superior in simulation |
| **Yaw Oscillation @ 1.61 Hz** | **45.87** | **83.89** | **+82.9%** | Severe rhythmic body waddle during trot |
| **Gyro Z RMS** | **0.287 rad/s** | **0.330 rad/s** | **+14.7%** | Elevated heading instability |
| **Peak Gyro Y** | **0.927 rad/s** | **1.057 rad/s** | **+14.0%** | Higher sagittal pitch kick on impact |
| **Action Jitter (Mean $\lVert\Delta a_k\rVert$)** | **0.1066** | **0.1261** | **+18.3%** | Policy hunting / higher command twitchiness |
| **Max Hip Signed Action** | **0.047 rad** | **0.086 rad** | **+83.0%** | Overly aggressive lateral foot placement |
| **RF Hip Action Variance ($\sigma$)** | **0.013 rad** | **0.026 rad** | **+100.0%** | Asymmetric, noisy right-side hip hunting |
| **Thigh Amplitude Variance ($\sigma$)** | **0.012 rad** | **0.019 rad** | **+58.3%** | Stride-to-stride inconsistency |
| **Diagonal Symmetry Error** | **0.039°** | **0.063°** | **+61.5%** | Asymmetric diagonal support phase |
| **Severe Foot Shocks ($>15\text{ m/s}^2$)** | 6 events | **2 events** | **-66.7%** | Reduced hard impacts (softer toe strike) |
| **Peak Contact Shock** | **16.89 m/s²** | **18.20 m/s²** | +1.31 m/s² | Isolated contact spike |

---

## 3. Deep Root Cause Analysis

Why did the model with the highest simulation score perform worse on physical hardware?

### 3.1 2nd-Order Observer Phase-Lag & Delayed Velocity Feedback
The calibrated 2nd-order observer ($\omega_n = 22.492\text{ rad/s}, \zeta = 0.889$) discretised via Tustin bilinear transform produces a resonant peak near $3.58\text{ Hz}$ and an underdamped step response ($1.0066$ overshoot). 
* In the nominal 1st-order filter (v154), the observer velocity signal $(y_k - y_{k-1})/\Delta t$ peaks immediately at step $k=0$ ($t = 0\text{ ms}$).
* In the 2nd-order filter (v155), the observer velocity signal **peaks at step $k=1$ ($t = 50\text{ ms}$)**.
* When this delayed velocity feedback is injected into `obs[24:36]`, it erodes the policy's closed-loop phase margin. On hardware, where real-world compliance, link friction, and ground contacts exist, this phase lag couples directly with the **1.61 Hz trot gait cadence** (0.8 Hz stride $\times$ 2 foot strikes), creating resonant body yaw hunting.

### 3.2 High-Gain Policy Over-Compensation
Because Arm 4 was trained against a rigid 50 ms delay in Isaac Lab, the neural policy learned higher corrective gains (particularly on lateral hips and thigh offsets) to force the delayed plant into desired foot trajectories. When transferred to physical hardware, these high gains magnified mechanical backlash ($3^\circ\text{--}5^\circ$ in the calf linkages), causing the policy to oscillate around neutral.

---

## 4. Methodological Significance for RSS 2027

Run **v155** provides a vital scientific lesson:
> **Higher-order state observers in the policy observation space can act as a double-edged sword.** While the 2nd-order model more accurately describes the open-loop physical actuator dynamics, feeding underdamped, phase-lagged synthetic velocity states into a closed-loop deep RL policy can destabilize physical locomotion.

This empirical result motivated the deployment of **Arm 3 (v156)**, which decouples the 50 ms matched plant delay from the 2nd-order observer to isolate whether plant latency matching alone achieves superior sim-to-real transfer.
