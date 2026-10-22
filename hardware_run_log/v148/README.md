# v148 Hardware Run Log: Yaw Steering Evaluation & Polarity Inversion Discovery
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.

**Log File:** [`pug_rl_20230302_210120.jsonl`](pug_rl_20230302_210120.jsonl) (736 steps, 36.80 s)  
**Run Date:** 2026-10-22  
**Deployment Model:** `policy.onnx` (`SHA256: 98020dc35422275e...`)  
**Configuration:** Evaluated reactive yaw steering via differential thigh offsets under `k_roll = 0.0`.

---

## 1. Run Summary & Telemetry Analysis

Run v148 tested differential thigh steering to directly eliminate the native left yaw drift observed in v147.

| Metric | v148 (Differential Yaw Test) | v147 Reference | Impact / Observation |
| :--- | :---: | :---: | :--- |
| **Duration** | **36.80 s** (736 steps) | 34.65 s (693 steps) | Steady continuous run |
| **Recovery Aborts** | **0** | 0 | Flawless recovery gate clearance |
| **Roll Attitude** | **$+6.63^\circ \pm 2.31^\circ$** | $+6.72^\circ \pm 2.08^\circ$ | Chassis roll tilt constant at $\approx +6.6^\circ$ |
| **Pitch Attitude** | **$-1.11^\circ \pm 3.83^\circ$** | $-0.82^\circ \pm 3.84^\circ$ | Level pitch |
| **Yaw Rate (Gyro Z)** | **$+0.0461\text{ rad/s}$ ($+2.64^\circ/\text{s}$)** | $+0.0497\text{ rad/s}$ ($+2.85^\circ/\text{s}$) | Persistent counter-clockwise drift |
| **Thigh Forward Disp** | FR: $+23.8$, FL: $+21.6$, BR: $+14.6$, BL: $+30.4$ | FR: $+25.1$, FL: $+20.1$, BR: $+15.9$, BL: $+29.0$ | **BL thigh extended to $+30.4\text{ PWM}$ ($\Delta = 15.8\text{ PWM}$ vs BR)** |
| **Accel Spikes > 15 m/s²** | **14 (max 24.8 m/s²)** | 13 (max 20.2 m/s²) | Normal ground contact profile |

---

## 2. Root Cause Discovery: Left-Leg Thigh Steering Polarity Inversion

In-depth mathematical audit of the reactive thigh steering implementation uncovered an active sign inversion on the robot's left flank:

1. **The Polarity Bug:**
   - In `pug_rl_node.py`, the differential yaw offset was added with the same sign across all legs:
     $$\Delta\theta_\text{thigh} = k_\text{yaw} \cdot \omega_z$$
   - Because left-side thighs use reversed hardware polarity (PWM $< 700$ is forward) while right-side thighs use positive polarity (PWM $> 300$ is forward), applying an un-inverted steering offset to the left legs drove them **forward** during a left drift ($\omega_z > 0$).
2. **Positive Feedback Effect:**
   - Instead of pulling the left legs back to steer right, the steering controller pushed the left legs forward (BL reached $+30.4\text{ PWM}$), actively reinforcing the leftward yaw torque!
   - This explained why initial attempts at differential yaw steering failed to reduce the drift rate below $+2.6^\circ/\text{s}$.
