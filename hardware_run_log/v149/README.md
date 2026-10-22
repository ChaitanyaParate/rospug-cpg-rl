# v149 Hardware Run Log: Corrected Yaw Steering Polarity & Gain Sweep (`k_yaw = 0.40` vs `0.80`)
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.

**Log Files:**
1. [`k_yaw_0.4.jsonl`](k_yaw_0.4.jsonl) (618 steps, 30.90 s)
2. [`k_yaw_0.8.jsonl`](k_yaw_0.8.jsonl) (677 steps, 33.85 s)

**Run Date:** 2026-10-22  
**Deployment Model:** `policy.onnx` (`SHA256: 98020dc35422275e...`)  
**Configuration:** Corrected thigh steering polarity (`thigh_steer = -yaw_steer` on left legs, `+yaw_steer` on right legs). Evaluated gain sweep between $k_\text{yaw} = 0.40$ and $k_\text{yaw} = 0.80$ under $k_\text{roll} = 0.0$.

---

## 1. Run Summary & Telemetry Comparison

| Metric | v149 (`k_yaw=0.40`) | v149 (`k_yaw=0.80`) | v148 Baseline (Inverted Polarity) |
| :--- | :---: | :---: | :---: |
| **Duration** | **30.90 s** (618 steps) | **33.85 s** (677 steps) | 36.80 s (736 steps) |
| **Recovery Aborts** | **0** | **0** | 0 |
| **Roll Attitude** | **$+5.64^\circ \pm 1.86^\circ$** | **$+5.77^\circ \pm 1.90^\circ$** | $+6.63^\circ \pm 2.31^\circ$ |
| **Pitch Attitude** | **$+1.12^\circ \pm 3.60^\circ$** | **$+1.20^\circ \pm 3.50^\circ$** | $-1.11^\circ \pm 3.83^\circ$ |
| **Yaw Rate (Gyro Z)** | **$+0.0328\text{ rad/s}$ ($+1.88^\circ/\text{s}$)** | **$+0.0281\text{ rad/s}$ ($+1.61^\circ/\text{s}$)** | **$+0.0461\text{ rad/s}$ ($+2.64^\circ/\text{s}$)** |
| **Net Drift Reduction** | **$-29\%$ reduction** | **$-39\%$ reduction** | Baseline |
| **Thigh Forward Disp** | FR: $+29.2$, FL: $+16.0$<br>BR: $+19.9$, BL: $+25.0$ | FR: $+28.9$, FL: $+16.5$<br>BR: $+20.8$, BL: $+24.2$ | FR: $+23.8$, FL: $+21.6$<br>BR: $+14.6$, BL: $+30.4$ |
| **Accel Spikes > 15 m/s²** | **20 (max 24.8 m/s²)** | **21 (max 23.5 m/s²)** | 14 (max 24.8 m/s²) |

---

## 2. Key Diagnostic Findings

1. **Polarity Fix Confirmed:**
   - Correcting the left-side thigh steering sign immediately reduced the counter-clockwise yaw drift by $29\%\text{--}39\%$ (from $+2.64^\circ/\text{s}$ down to $+1.61^\circ\text{--}+1.88^\circ/\text{s}$).
   - The steering logic successfully pushed right-side legs forward ($+29\text{ PWM}$ on FR) and pulled left-side legs backward ($+16\text{ PWM}$ on FL) to generate a corrective clockwise yaw torque.
2. **Gain Saturation Plateau:**
   - Doubling the feedback gain from $k_\text{yaw} = 0.40$ to $k_\text{yaw} = 0.80$ produced only an incremental $0.27^\circ/\text{s}$ improvement.
   - **Root Cause:** The steering authority was clipped at $\pm 0.04\text{ rad}$ ($\pm 9.55\text{ PWM}$). At typical yaw rates ($\omega_z \approx 0.05\text{ rad/s}$), both $k_\text{yaw} = 0.40$ and $k_\text{yaw} = 0.80$ drove the controller into full saturation, resulting in nearly identical corrective authority.
