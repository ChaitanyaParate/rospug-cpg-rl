# v144 Hardware Run Log: Active Yaw Damping & Hip Kinematics Analysis
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.

**Log File:** [`pug_rl_20230302_210057.jsonl`](pug_rl_20230302_210057.jsonl) (695 steps, 34.70 s)  
**Run Date:** 2026-10-22  
**Deployment Model:** `policy.onnx` (`SHA256: 98020dc35422275e...`)  
**Configuration:** `k_roll: 0.40`, `k_yaw: 0.50`, `PWM_HI[BL] = 530`, `PWM_LO[BR] = 470`.

---

## 1. Run Summary & Telemetry

| Metric | v144 Value (`k_roll=0.40, k_yaw=0.50`) | v143 Baseline (`k_roll=0.40`) | v138 Baseline (`k_roll=0.0`) |
| :--- | :---: | :---: | :---: |
| **Duration** | **34.70 s** (695 steps) | 34.90 s (699 steps) | 31.65 s (634 steps) |
| **Gait Stability** | Fluid, smooth | Fluid, smooth | Steady |
| **Forward Velocity ($v_x$)** | $+0.186\text{ m/s}$ | $+0.186\text{ m/s}$ | $+0.183\text{ m/s}$ |
| **Roll Attitude** | $+6.26^\circ \pm 2.96^\circ$ | $+5.19^\circ \pm 2.60^\circ$ | $+6.90^\circ \pm 2.94^\circ$ |
| **Pitch Attitude** | $-2.53^\circ \pm 4.29^\circ$ | $-0.87^\circ \pm 3.70^\circ$ | $+0.31^\circ \pm 5.34^\circ$ |
| **Yaw Rate (Gyro Z)** | **$+0.0303\text{ rad/s}$ ($+1.74^\circ/\text{s}$)** | **$+0.0118\text{ rad/s}$ ($+0.68^\circ/\text{s}$)** | $+0.0258\text{ rad/s}$ ($+1.48^\circ/\text{s}$) |
| **Net Integrated Yaw** | **$+60.3^\circ$ left** | $+23.6^\circ$ left | $+46.8^\circ$ left |
| **Turning Radius** | **$R = 6.12\text{ m}$** | $R = 15.72\text{ m}$ | $R = 7.10\text{ m}$ |
| **Accel Spikes > 15 m/s²** | **6 (max 22.7 m/s²)** | 14 (max 24.6 m/s²) | 0 |
| **BL Calf Peak (ID 12)** | **530 PWM (clamped)** | 530 PWM (clamped) | 463 PWM |

---

## 2. Hip Actuator Telemetry Breakdown (Root Cause of Left Drift)

During the run, the 4 hip servos operated with a continuous, persistent deflection:

| Joint | Servo ID | Polarity Definition | Commanded Mean PWM | Net Physical Displacement |
| :--- | :---: | :---: | :---: | :---: |
| **FR Hip** | **1** | `<500 Outward, >500 Inward` | **`511.2 PWM`** | **Tucked INWARD by +11.2 PWM** |
| **FL Hip** | **4** | `<500 Inward, >500 Outward` | **`511.2 PWM`** | **Splayed OUTWARD by +11.2 PWM** |
| **BR Hip** | **7** | `<500 Inward, >500 Outward` | **`488.6 PWM`** | **Tucked INWARD by -11.4 PWM** |
| **BL Hip** | **10** | `<500 Outward, >500 Inward` | **`489.1 PWM`** | **Splayed OUTWARD by -10.9 PWM** |

### Physical Consequence:
1. **Asymmetric Stance Geometry:**
   - Both **left legs (FL & BL)** are splayed **OUTWARD** by $\approx 11\text{ PWM}$ ($\approx 2.6^\circ$).
   - Both **right legs (FR & BR)** are pulled **INWARD** by $\approx 11\text{ PWM}$ ($\approx 2.6^\circ$).
2. **Left-Biased Ground Reaction Moment Arm:**
   - The entire base of support is shifted to the left relative to the robot's center of mass.
   - The left feet stride at a wider lateral radius from the robot centerline, generating a continuous counter-clockwise yaw steering moment (left turn) that overpowers thigh yaw damping.
3. **Inverted Roll Compensation Sign:**
   - When the robot rolled right ($+6.3^\circ$), the hip roll compensation pulled the right legs inward instead of splaying them outward to support the tilt, compounding both the rightward roll lean and the leftward heading drift.
