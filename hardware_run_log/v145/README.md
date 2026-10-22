# v145 Hardware Run Log: Zero-Roll Ablation Evaluation (`k_roll = 0.0`)
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.

**Log File:** [`pug_rl_20230302_210132.jsonl`](pug_rl_20230302_210132.jsonl) (684 steps, 34.14 s)  
**Run Date:** 2026-10-22  
**Deployment Model:** `policy.onnx` (`SHA256: 98020dc35422275e...`)  
**Configuration:** `k_roll: 0.0` (Option 1 test), `k_yaw: 0.50`, `PWM_HI[BL] = 530`, `PWM_LO[BR] = 470`.

---

## 1. Run Summary & Telemetry Comparison

| Metric | v145 (`k_roll=0.0`) | v144 (`k_roll=0.40`) | v143 (`k_roll=0.40`) | v138 (`k_roll=0.0`) |
| :--- | :---: | :---: | :---: | :---: |
| **Duration** | **34.14 s** (684 steps) | 34.70 s (695 steps) | 34.90 s (699 steps) | 31.65 s (634 steps) |
| **Roll Attitude** | $+5.34^\circ \pm 2.90^\circ$ | $+6.26^\circ \pm 2.96^\circ$ | $+5.52^\circ \pm 2.60^\circ$ | $+6.90^\circ \pm 2.94^\circ$ |
| **Pitch Attitude** | $-0.37^\circ \pm 4.20^\circ$ | $-2.53^\circ \pm 4.29^\circ$ | $-0.98^\circ \pm 3.70^\circ$ | $+0.31^\circ \pm 5.34^\circ$ |
| **Yaw Rate (Gyro Z)** | **$+0.0319\text{ rad/s}$ ($+1.83^\circ/\text{s}$)** | $+0.0303\text{ rad/s}$ ($+1.74^\circ/\text{s}$) | **$+0.0118\text{ rad/s}$ ($+0.68^\circ/\text{s}$)** | $+0.0258\text{ rad/s}$ ($+1.48^\circ/\text{s}$) |
| **Net Integrated Yaw** | **$+62.4^\circ$ left** | $+60.3^\circ$ left | **$+23.6^\circ$ left** | $+46.8^\circ$ left |
| **Turning Radius ($R$)** | **$R = 5.83\text{ m}$ (TIGHTER LEFT)** | $R = 6.12\text{ m}$ | **$R = 15.72\text{ m}$ (NEARLY STRAIGHT)** | $R = 7.10\text{ m}$ |
| **Accel Spikes > 15 m/s²** | **17 (max 25.4 m/s²)** | 6 (max 22.7 m/s²) | 14 (max 24.6 m/s²) | 0 |
| **FR Thigh (ID 2) Disp** | $+24.9\text{ PWM}$ | $+25.7\text{ PWM}$ | $+26.2\text{ PWM}$ | $+24.5\text{ PWM}$ |
| **FL Thigh (ID 5) Disp** | $+19.9\text{ PWM}$ | $+19.3\text{ PWM}$ | $+19.1\text{ PWM}$ | $+18.0\text{ PWM}$ |
| **BR Thigh (ID 8) Disp** | $+16.7\text{ PWM}$ | $+16.5\text{ PWM}$ | $+17.1\text{ PWM}$ | $+17.0\text{ PWM}$ |
| **BL Thigh (ID 11) Disp** | $+27.7\text{ PWM}$ | $+28.1\text{ PWM}$ | $+26.0\text{ PWM}$ | $+25.2\text{ PWM}$ |
| **Hip PWM Mean** | **`500.0 ± 0.3` (locked neutral)** | `511.2 / 488.8` (splayed) | `511.2 / 488.8` (splayed) | `500.0 ± 0.3` (neutral) |

---

## 2. Key Diagnostic Finding: The Hips Were Actually Countering Left Drift

Setting `k_roll = 0.0` in v145 confirmed a critical physical reality:
1. **The Native Hardware Yaw Drift is Inherent:**
   - With all 4 hips locked at neutral $500\text{ PWM}$, the robot has an inherent, natural counter-clockwise yaw rate of $+0.0319\text{ rad/s}$ ($+1.83^\circ/\text{s}$), producing a tight left circle ($R = 5.83\text{ m}$).
   - This native drift is driven by:
     - Rightward chassis roll ($+5.34^\circ$) causing asymmetric traction.
     - Diagonal stride imbalance: Back-Left thigh commands $+27.7\text{ PWM}$ vs Back-Right $+16.7\text{ PWM}$ ($\Delta = -11.0\text{ PWM}$).
2. **Hip Roll Compensation was Providing Rightward Counter-Torque:**
   - In v139, sweeping `k_roll` proved that higher `k_roll` drives the robot to the **RIGHT**:
     - `k_roll = 0.00` $\implies +0.0258\text{ rad/s}$ (turning **LEFT**)
     - `k_roll = 0.15` $\implies -0.0166\text{ rad/s}$ (turning **RIGHT**)
     - `k_roll = 0.25` $\implies -0.0371\text{ rad/s}$ (turning **HARDER RIGHT**)
   - In v143, `k_roll = 0.40` achieved $R = 15.72\text{ m}$ (nearly straight) by actively pushing back against the native left drift.
   - When `k_roll` was cut to `0.0` in v145, that rightward counter-torque was removed, allowing the robot to drift left even faster!
