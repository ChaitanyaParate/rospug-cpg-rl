# v150 Hardware Run Log: EMA Filter & Deadband Evaluation on Yaw Feedback
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.

**Log File:** [`pug_rl_20230302_210037.jsonl`](pug_rl_20230302_210037.jsonl) (915 steps, 45.75 s)  
**Run Date:** 2026-10-22  
**Deployment Model:** `policy.onnx` (`SHA256: 98020dc35422275e...`)  
**Configuration:** Evaluated EMA low-pass filtering ($\alpha = 0.10$) and soft deadband ($0.02\text{ rad/s}$) on gyro Z feedback to isolate high-frequency footfall chatter from mean heading drift.

---

## 1. Run Summary & Telemetry Analysis

| Metric | v150 (EMA Filter + Deadband) | v149 Reference (`k_yaw=0.80`) | Impact / Observation |
| :--- | :---: | :---: | :--- |
| **Duration** | **45.75 s** (915 steps) | 33.85 s (677 steps) | Long continuous run |
| **Recovery Aborts** | **0** | 0 | Flawless gate pass |
| **Roll Attitude** | **$+6.19^\circ \pm 2.18^\circ$** | $+5.77^\circ \pm 1.90^\circ$ | Rightward chassis lean persisted |
| **Pitch Attitude** | **$+0.35^\circ \pm 4.63^\circ$** | $+1.20^\circ \pm 3.50^\circ$ | Flat pitch attitude |
| **Yaw Rate (Gyro Z)** | **$+0.0274\text{ rad/s}$ ($+1.57^\circ/\text{s}$)** | $+0.0281\text{ rad/s}$ ($+1.61^\circ/\text{s}$) | **Virtually no change in net drift rate** |
| **Thigh Forward Disp** | FR: $+28.2$, FL: $+17.4$<br>BR: $+19.3$, BL: $+26.0$ | FR: $+28.9$, FL: $+16.5$<br>BR: $+20.8$, BL: $+24.2$ | Saturated differential thigh commands |
| **Accel Spikes > 15 m/s²** | **26 (max 30.0 m/s²)** | 21 (max 23.5 m/s²) | Impact spikes persisted |

---

## 2. Key Findings & Architectural Takeaways

1. **Filtering & Deadbands Do Not Fix Stance Loading Asymmetry:**
   - Applying an EMA filter ($\alpha = 0.10$) and a $0.02\text{ rad/s}$ deadband smoothed out high-frequency IMU gyro oscillations, but the mean heading drift remained unchanged at $+1.57^\circ/\text{s}$.
   - The root driver of the drift is not sensor noise, but persistent $+6.2^\circ$ rightward chassis roll combined with differential ground traction.
2. **Rejection of Layered Control Complexity:**
   - Stacking software filters, deadband logic, and reactive offsets added phase lag and unnecessary algorithmic complexity without addressing the physical stance dynamics.
   - User directive established: strip unmodeled control filters and revert to clean, git-grounded baseline kinematics.
