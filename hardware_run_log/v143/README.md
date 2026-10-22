# v143 Hardware Run Log: Knee-Strike Elimination & Roll Tuning (`k_roll = 0.15, 0.20, 0.40`)
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.

**Log Files:**
1. [`k_roll_0.15.jsonl`](k_roll_0.15.jsonl) (`k_roll = 0.15`, 503 steps, 25.10 s)
2. [`k_roll_0.20.jsonl`](k_roll_0.20.jsonl) (`k_roll = 0.20`, 644 steps, 32.27 s)
3. [`k_roll_0.40.jsonl`](k_roll_0.40.jsonl) (`k_roll = 0.40`, 699 steps, 34.90 s)

**Run Date:** 2026-10-22  
**Deployment Model:** `policy.onnx` (`SHA256: 98020dc35422275e...`)  
**Actuator Configuration:** Rear Swing Lift Hard Ceilings enforced: `PWM_HI[BL] = 530`, `PWM_LO[BR] = 470`.

---

## 1. Run Summary & Telemetry Comparison Across Sweep

| Metric | `k_roll = 0.15` | `k_roll = 0.20` | `k_roll = 0.40` | v142 Baseline (`k_roll=0.11`) |
| :--- | :---: | :---: | :---: | :---: |
| **Duration** | **25.10 s** (503 steps) | **32.27 s** (644 steps) | **34.90 s** (699 steps) | 19.70 s (395 steps) |
| **Gait Quality** | **Much better**, fluid | **Much better**, fluid | **Much better**, fluid | Violent impacts |
| **Recovery Aborts** | **0** | **0** | **0** | 0 |
| **Forward Velocity ($v_x$)** | $+0.185\text{ m/s}$ | $+0.189\text{ m/s}$ | $+0.186\text{ m/s}$ | $+0.185\text{ m/s}$ |
| **Roll Attitude** | $+5.81^\circ \pm 2.65^\circ$ | $+5.53^\circ \pm 2.51^\circ$ | $+5.19^\circ \pm 2.60^\circ$ | $+10.45^\circ \pm 4.91^\circ$ |
| **Pitch Attitude** | $-0.33^\circ \pm 3.37^\circ$ | $-0.26^\circ \pm 3.58^\circ$ | $-0.87^\circ \pm 3.70^\circ$ | $+0.04^\circ \pm 6.02^\circ$ |
| **Yaw Rate (Gyro Z)** | **$+0.0253\text{ rad/s}$ ($+1.45^\circ/\text{s}$)** | **$+0.0356\text{ rad/s}$ ($+2.04^\circ/\text{s}$)** | **$+0.0118\text{ rad/s}$ ($+0.68^\circ/\text{s}$)** | $+0.0707\text{ rad/s}$ ($+4.05^\circ/\text{s}$) |
| **Net Integrated Yaw** | **$+36.4^\circ$ left** | **$+65.7^\circ$ left** | **$+23.6^\circ$ left** | $+80.0^\circ$ left |
| **Turning Radius** | **$R = 7.31\text{ m}$** | **$R = 5.32\text{ m}$** | **$R = 15.72\text{ m}$** | $R = 2.62\text{ m}$ |
| **Peak Accel Z Spikes** | **$23.6\text{ m/s}^2$** | **$21.3\text{ m/s}^2$** | **$24.6\text{ m/s}^2$** | **$32.2\text{ m/s}^2$** (violent knee strikes) |
| **BL Calf Peak PWM (ID 12)** | **530 (clamped)** | **530 (clamped)** | **530 (clamped)** | 551 (knee struck ground) |
| **BR Calf Min PWM (ID 9)** | **470 (clamped)** | **470 (clamped)** | **470 (clamped)** | 450 |

---

## 2. Key Observations & Findings

1. **Back-Left Knee Slamming 100% Solved:**
   - Enforcing `PWM_HI[BL] = 530` clamped the BL swing peak from $551\text{ PWM}$ down to $530\text{ PWM}$.
   - Vertical acceleration shocks dropped from $>32\text{ m/s}^2$ to normal stance touchdown levels ($\le 24\text{ m/s}^2$).
   - The user confirmed: **"much much better"**.
2. **Dramatic Straightening at `k_roll = 0.40`:**
   - At `k_roll = 0.40`, the yaw rate dropped to **$+0.0118\text{ rad/s}$ ($+0.68^\circ/\text{s}$)**, expanding the turning circle from $R = 2.6\text{ m}$ out to **$R = 15.72\text{ m}$** (an almost straight-line trajectory).
   - Net heading turn was reduced to only $+23.6^\circ$ across 35 seconds of continuous walking.
3. **Source of Residual $+0.68^\circ/\text{s}$ Left Drift:**
   - Telemetry shows persistent diagonal thigh asymmetry across all 3 runs:
     - **Front-Right (FR) Thigh:** Strode $+24.7\text{ PWM}$ ($+5.9^\circ$) forward.
     - **Front-Left (FL) Thigh:** Strode $+17.8\text{ PWM}$ ($+4.3^\circ$) forward.
     - **Delta FR vs FL:** Front-Right drives $+6.9\text{ PWM}$ ($+1.7^\circ$) further forward than Front-Left.
   - Because the right front leg pushes harder forward and the body has a residual $+5.2^\circ$ rightward tilt, a small residual counter-clockwise steering moment remains.
