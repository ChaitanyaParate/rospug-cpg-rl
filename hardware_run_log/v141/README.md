# v141 Hardware Run Log: Shifted Calf Neutral Centers (`BR=480`, `BL=520`) & Turning Circle Analysis
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.

**Log File:** [`pug_rl_20230302_210551.jsonl`](pug_rl_20230302_210551.jsonl)  
**Run Date:** 2026-10-22  
**Deployment Model:** `policy.onnx` (`SHA256: 98020dc35422275e...`)  
**Actuator Configuration:** `self._servo_centers` updated to **`BR_calf = 480`**, **`BL_calf = 520`**; `calf_swing_limit_rear: 0.14`, `roll_comp_gain (k_roll): 0.05`.

---

## 1. Run Summary & Core Metrics

| Metric | v141 Value | v140 Baseline (`k_roll=0.08`) | Observation |
| :--- | :---: | :---: | :--- |
| **Duration** | **29.35 s** (588 steps) | 29.30 s (587 steps) | Continuous, smooth walk ("very good movement") |
| **Recovery Aborts** | **0** | 0 | Perfect stability gate clearance |
| **Forward Velocity ($v_x$)** | **$+0.183\text{ m/s}$** | $+0.184\text{ m/s}$ | Stable, fast forward gait (target $0.20\text{ m/s}$) |
| **Roll Attitude** | **$+10.62^\circ \pm 4.36^\circ$** (peak $+18.11^\circ$) | $+7.36^\circ \pm 3.33^\circ$ | Increased rightward tilt under lower $k_\text{roll}=0.05$ |
| **Pitch Attitude** | $+0.41^\circ \pm 6.17^\circ$ | $+0.43^\circ \pm 5.02^\circ$ | Neutral pitch trim |
| **Yaw Rate (Gyro Z)** | **$+0.0623\text{ rad/s}$ ($+3.57^\circ/\text{s}$)** | $+0.0228\text{ rad/s}$ ($+1.31^\circ/\text{s}$) | **Continuous counter-clockwise circle (left turn)** |
| **Net Integrated Yaw** | **$+104.87^\circ$ left** | $+38.39^\circ$ left | $\approx 105^\circ$ turn over 29.3 s |
| **Turning Radius** | **$R \approx 2.94\text{ m}$** (Diameter $\approx 5.9\text{ m}$) | $R \approx 8.1\text{ m}$ | Defined circular trajectory |

---

## 2. Servo Actuation & Movement Ranges

| Servo ID | Joint Name | Commanded PWM Range | Span (PWM) | Span (Degrees) | Mean ± Std PWM | Physical / Safety Clamp | Saturation % |
| :---: | :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| **ID 1** | **FR Hip** | `[499, 505]` | 6 | 1.4° | $502.2 \pm 1.3$ | `[440, 655]` | 0.0% |
| **ID 2** | **FR Thigh** | `[283, 378]` | 95 | 22.8° | $324.9 \pm 31.6$ | `[130, 770]` | 0.0% |
| **ID 3** | **FR Calf** | `[450, 531]` | 81 | 19.4° | $499.2 \pm 35.7$ | `[340, 690]` | 0.0% |
| **ID 4** | **FL Hip** | `[498, 507]` | 9 | 2.2° | $502.2 \pm 2.0$ | `[325, 550]` | 0.0% |
| **ID 5** | **FL Thigh** | `[630, 739]` | 109 | 26.2° | $682.1 \pm 36.5$ | `[260, 855]` | 0.0% |
| **ID 6** | **FL Calf** | `[467, 550]` | 83 | 19.9° | $499.3 \pm 36.7$ | `[370, 660]` | 0.0% |
| **ID 7** | **BR Hip** | `[496, 500]` | 4 | 1.0° | $497.5 \pm 1.1$ | `[330, 550]` | 0.0% |
| **ID 8** | **BR Thigh** | `[260, 369]` | 109 | 26.2° | $317.0 \pm 36.6$ | `[ 30, 760]` | 0.0% |
| **ID 9** | **BR Calf** | `[450, 515]` | 65 | 15.6° | $488.0 \pm 29.3$ | `[345, 650]` | 0.0% |
| **ID 10** | **BL Hip** | `[496, 501]` | 5 | 1.2° | $497.8 \pm 1.0$ | `[465, 655]` | 0.0% |
| **ID 11** | **BL Thigh** | `[621, 717]` | 96 | 23.0° | $674.4 \pm 31.9$ | `[240, 770]` | 0.0% |
| **ID 12** | **BL Calf** | `[484, 551]` | 67 | 16.1° | $512.2 \pm 30.3$ | `[355, 620]` | 0.0% |

---

## 3. Left Turning Circle Root Cause Analysis

Two primary physical mechanisms generated the circular trajectory:

### A. Under-Compensated Roll Tilt ($k_\text{roll} = 0.05$ vs Sweet Spot $0.11$)
- In v141, `roll_comp_gain` was set to `0.05`.
- At this lower gain, the robot leaned $+10.62^\circ$ rightward (peaking at $+18.11^\circ$).
- Leaning right shifts chassis weight onto the right feet. The right feet maintain strong ground grip/propulsion while the left feet experience unloading, acting as a pivot that rotates the robot counter-clockwise (leftward).

### B. Diagonal Stride Asymmetry (RF + LB vs LF + RB)
- The diagonal pair **(RF + LB)** strode significantly further forward than **(LF + RB)**:
  - **RF Thigh:** $+26.6\text{ PWM}$ forward from neutral 300.
  - **LB Thigh:** $+27.3\text{ PWM}$ forward from neutral 700.
  - **LF Thigh:** $+19.4\text{ PWM}$ forward from neutral 700.
  - **RB Thigh:** $+18.4\text{ PWM}$ forward from neutral 300.
- With RF (front right) pushing further forward while heavily loaded by the rightward roll tilt, the chassis experiences an unbalanced yaw moment steering into a continuous left circle ($R \approx 2.94\text{ m}$).
