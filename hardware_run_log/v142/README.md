# v142 Hardware Run Log: Multi-Gain Roll Sweep (`k_roll = 0.11, 0.20, 0.40`), Left Turning Circle & Back-Left Knee Strike
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.

**Log Files:**
1. [`k_roll_0.11.jsonl`](k_roll_0.11.jsonl) (`k_roll = 0.11`, 395 steps, 19.70 s)
2. [`k_roll_0.20.jsonl`](k_roll_0.20.jsonl) (`k_roll = 0.20`, 475 steps, 23.70 s)
3. [`k_roll_0.40.jsonl`](k_roll_0.40.jsonl) (`k_roll = 0.40`, 494 steps, 24.65 s)

**Run Date:** 2026-10-22  
**Deployment Model:** `policy.onnx` (`SHA256: 98020dc35422275e...`)  
**Actuator Configuration:** `self._servo_centers` set to **`BR_calf = 480`**, **`BL_calf = 520`**; software PWM limits reverted to physical stops (`[345, 650]` for BR, `[355, 620]` for BL).

---

## 1. Run Telemetry Overview Across Sweep

| Metric | `k_roll = 0.11` | `k_roll = 0.20` | `k_roll = 0.40` |
| :--- | :---: | :---: | :---: |
| **Duration** | **19.70 s** (395 steps) | **23.70 s** (475 steps) | **24.65 s** (494 steps) |
| **Movement Quality** | Very good, fluid gait | Very good, fluid gait | Very good, fluid gait |
| **Recovery Aborts** | **0** | **0** | **0** |
| **Forward Velocity ($v_x$)** | $+0.185\text{ m/s}$ | $+0.183\text{ m/s}$ | $+0.183\text{ m/s}$ |
| **Roll Attitude** | $+10.45^\circ \pm 4.91^\circ$ | $+8.75^\circ \pm 4.19^\circ$ | $+9.11^\circ \pm 4.79^\circ$ |
| **Yaw Rate (Gyro Z)** | **$+0.0707\text{ rad/s}$ ($+4.05^\circ/\text{s}$)** | **$+0.0434\text{ rad/s}$ ($+2.49^\circ/\text{s}$)** | **$+0.0726\text{ rad/s}$ ($+4.16^\circ/\text{s}$)** |
| **Net Integrated Yaw** | **$+80.0^\circ$ left** | **$+59.1^\circ$ left** | **$+102.8^\circ$ left** |
| **Turning Radius** | **$R = 2.62\text{ m}$** | **$R = 4.22\text{ m}$** | **$R = 2.52\text{ m}$** |
| **Peak Accel Z Spikes** | **$31.7\text{ m/s}^2$** | **$26.3\text{ m/s}^2$** | **$32.2\text{ m/s}^2$** |
| **BL Calf PWM Range (ID 12)** | `[484, 551]` (peak 551) | `[484, 551]` (peak 551) | `[484, 551]` (peak 551) |
| **BR Calf PWM Range (ID 9)** | `[450, 515]` | `[450, 515]` | `[450, 515]` |

---

## 2. Root Cause of Back-Left Knee Ground Slamming

Telemetry isolates the exact physical reason why only the **back-left knee** is slamming on the floor:

1. **Shifted Neutral Center Multiplied by Unclamped Swing:**
   - In v140, `BL_calf (ID 12)` was centered at **500 PWM**, and its swing lift was capped at **530 PWM** (knee cleared the ground with max accel $\le 25\text{ m/s}^2$).
   - In v141/v142, `BL_calf` center was shifted from 500 to **520 PWM**, and the software clamp was reverted to 620.
   - Consequently, the entire $0.14\text{ rad}$ swing excursion shifted upward:
     $$\text{BL Calf Range jumped from } [463, 530] \longrightarrow [484, 551]\text{ PWM}$$
2. **Kinematic Clearance Violation at 551 PWM:**
   - In BL calf geometry, `PWM > 500` is **knee flexion / swing retraction**.
   - At **551 PWM**, the four-bar linkage draws the foot acutely upward toward the rear pelvis. The knee joint vertex (tibia-femur elbow) protrudes downward and collides violently with the floor during swing.
   - Every single run in v142 produced 11–20 violent vertical shocks (**up to $32.2\text{ m/s}^2$**) exclusively during the BL swing phase.
3. **Why BR Knee Did Not Slam:**
   - BR calf operates inversely (`PWM < 500` is swing lift). At center 480, BR reached `[450, 515]`, so its stance ground push was reduced while swing stayed clear. Only the left rear leg hit the floor.

---

## 3. Root Cause of the Continuous Left-Turning Circle

Despite sweeping `k_roll` from $0.11$ up to $0.40$, the robot turned left in all three cases ($R \approx 2.5\text{--}4.2\text{ m}$):

1. **Rear Asymmetry from Shifted Neutral Points:**
   - Setting `BR = 480` (shorter push) and `BL = 520` (shorter push + higher swing lift reaching 551) altered the bilateral balance of the rear chassis.
   - The BL knee impacting the ground on every stride acted as a mechanical anchor/drag on the rear-left corner, yawing the chassis counter-clockwise into a left circle.
2. **Persistent Rightward Roll ($+9^\circ\text{--}10^\circ$):**
   - In body coordinates, roll stayed between $+8.75^\circ$ and $+10.45^\circ$ in all 3 runs.
   - The heavily loaded right feet (FR + BR) provided high traction while the unloaded left feet slipped, sustaining positive yaw rate ($\omega_z = +0.043\text{--}0.073\text{ rad/s} = +2.5^\circ\text{--}4.2^\circ/\text{s}$).
3. **Thigh Drive Asymmetry:**
   - FR front thigh strode $+24.5\text{ PWM}$ forward while FL front thigh strode $+17.5\text{ PWM}$ forward.
   - The front-right leg consistently drove $\approx 7\text{ PWM}$ ($1.7^\circ$) further forward than the front-left leg, pushing the nose around to the left.
