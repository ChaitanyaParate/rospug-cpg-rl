# v147 Hardware Run Log: Uncompensated Baseline & Native Left Drift Characterisation
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.

**Log File:** [`pug_rl_20230302_210106.jsonl`](pug_rl_20230302_210106.jsonl) (693 steps, 34.65 s)  
**Run Date:** 2026-10-22  
**Deployment Model:** `policy.onnx` (`SHA256: 98020dc35422275e...`)  
**Configuration:** `k_roll: 0.0`, `cmd_vx: 0.20`, `trot_duty_factor: 0.60`, `calf_swing_limit_front: 0.24`, `calf_swing_limit_rear: 0.14`.

---

## 1. Run Summary & Telemetry Analysis

Run v147 established an unassisted baseline with roll and yaw compensators disabled (`k_roll = 0.0`) to directly measure the raw mechanical and network bias of the Run 52 policy.

| Metric | v147 (`k_roll=0.0`) | v146 Reference (`k_roll=0.40`) | Impact / Observation |
| :--- | :---: | :---: | :--- |
| **Duration** | **34.65 s** (693 steps) | 38.40 s (768 steps) | Full continuous run |
| **Recovery Aborts** | **0** | 0 | Clean stability margin |
| **Roll Attitude** | **$+6.72^\circ \pm 2.08^\circ$** | $+6.73^\circ \pm 2.37^\circ$ | Rightward chassis roll bias remains static |
| **Pitch Attitude** | **$-0.82^\circ \pm 3.84^\circ$** | $-2.55^\circ \pm 4.16^\circ$ | Leveled pitch |
| **Yaw Rate (Gyro Z)** | **$+0.0497\text{ rad/s}$ ($+2.85^\circ/\text{s}$)** | $+0.0236\text{ rad/s}$ ($+1.35^\circ/\text{s}$)** | **Severe counter-clockwise (left) yaw drift** |
| **Hip PWM Mean** | `500.0 ± 0.2` (locked neutral) | `511.3 / 488.4` (splayed) | Hips strictly held at standing neutral |
| **Thigh Forward Disp** | FR: $+25.1$, FL: $+20.1$, BR: $+15.9$, BL: $+29.0$ | FR: $+26.3$, FL: $+19.1$, BR: $+21.6$, BL: $+23.5$ | **Severe diagonal thigh asymmetry ($\Delta = 13.1\text{ PWM}$)** |
| **Accel Spikes > 15 m/s²** | **13 (max 20.2 m/s²)** | 14 (max 26.3 m/s²) | Moderate impact profile |

---

## 2. Root Cause Analysis of Severe Left Yaw Drift

Disabling hip roll compensation exposed the full magnitude of the native left-turning bias:

1. **Massive Diagonal Thigh Propulsion Imbalance:**
   - The Back-Left (BL) thigh drove forward by $+29.0\text{ PWM}$ counts ($+6.96^\circ$), whereas the Back-Right (BR) thigh drove forward by only $+15.9\text{ PWM}$ counts ($+3.82^\circ$).
   - This diagonal force couple ($\Delta = 13.1\text{ PWM}$ or $3.14^\circ$) pushed the left rear forward while anchoring the right rear, directly driving the robot into a tight counter-clockwise circle at $+2.85^\circ/\text{s}$ ($R \approx 4.0\text{ m}$).
2. **Right-Side Pivot Effect:**
   - Under $+6.72^\circ$ rightward roll, the right-side legs bore higher normal load, while the left-side legs slipped and pushed with high amplitude, accentuating the left spin.
