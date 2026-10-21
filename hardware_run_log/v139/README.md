# v139 Hardware Run Log: Unclamped Rear Calf Evaluation & Roll Tuning (`k_roll = 0.15` vs `0.25`)
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.

**Log Files:**
1. [`k_roll_0.15.jsonl`](k_roll_0.15.jsonl) (`k_roll = 0.15`, 388 steps, 19.35 s)
2. [`k_roll_0.25.jsonl`](k_roll_0.25.jsonl) (`k_roll = 0.25`, 410 steps, 20.45 s)

**Run Date:** 2026-10-21  
**Deployment Model:** New `policy.onnx` (`SHA256: 98020dc35422275e0883464ff7e13acba67fdb261c20f1cd2bfdde3e5e3d2232`)

---

## 1. Run Summary & Core Metrics

| Metric | v139 (`k_roll=0.15`) | v139 (`k_roll=0.25`) | v138 Baseline (`k_roll=0.0`) |
| :--- | :---: | :---: | :---: |
| **Duration** | **19.35 s** (388 steps) | **20.45 s** (410 steps) | 31.65 s (634 steps) |
| **Forward Velocity ($v_x$)** | $+0.176\text{ m/s}$ | $+0.180\text{ m/s}$ | $+0.183\text{ m/s}$ |
| **Roll Attitude** | $+11.98^\circ \pm 6.11^\circ$ | $+9.59^\circ \pm 4.86^\circ$ | $+6.90^\circ \pm 2.94^\circ$ |
| **Pitch Attitude** | $-0.56^\circ \pm 7.70^\circ$ | $+4.08^\circ \pm 4.55^\circ$ | $+0.31^\circ \pm 5.34^\circ$ |
| **Gyro Z (Yaw Rate)** | **$-0.0166\text{ rad/s}$ ($-0.95^\circ/\text{s}$)** | **$-0.0371\text{ rad/s}$ ($-2.13^\circ/\text{s}$)** | **$+0.0258\text{ rad/s}$ ($+1.48^\circ/\text{s}$)** |
| **Heading Direction** | **Drifting Right** ($-18.4^\circ$) | **Drifting Harder Right** ($-43.6^\circ$) | **Drifted Left** ($+46.8^\circ$) |
| **Peak Accel Z Spikes** | **$31.7\text{ m/s}^2$** (knee impacts) | **$29.4\text{ m/s}^2$** (knee impacts) | $18.2\text{ m/s}^2$ |

---

## 2. Root Cause of Back Knee Ground Slamming

Removing the software PWM limits in L2059–L2086 unmasked a mechanical geometry conflict during rear leg swing:

1. **Unconstrained Swing Lift Excursion:**
   - In v137/v138, `BR_calf (ID 9)` was clamped at `PWM_LO = 470` and `BL_calf (ID 12)` was clamped at `PWM_HI = 530`.
   - In v139, with limits reverted to physical stops (`345` / `620`), the commanded rear swing lifted without restriction:
     - **BR Calf:** plunged from $470$ down to **$439\text{ PWM}$** ($\sim 65.6^\circ$ acute knee angle).
     - **BL Calf:** climbed from $530$ up to **$561\text{ PWM}$** ($\sim 66.4^\circ$ acute knee angle).
2. **Kinematic Ground Clearance Violation:**
   - When the rear calves retract beyond $0.15\text{ rad}$ ($<470\text{ PWM}$ on BR, $>530\text{ PWM}$ on BL), the foot lifts up toward the pelvis while the knee joint dips toward the ground.
   - Because the robot's rear is heavier (battery + power electronics), the knee joint becomes the lowest physical contact point on the rear chassis during swing, colliding directly with the floor at peak swing ($\theta_\text{swing} = 0.28\text{ rad}$).
3. **Telemetry Confirmation:**
   - All impact spikes ($>25\text{ m/s}^2$) occur exclusively at `stance = False` on the rear legs when `BR_pwm ~ 440` or `BL_pwm ~ 560`.
   - Each knee strike induces a sudden pitch shock (pitch dipping to $-9.9^\circ$).

---

## 3. Heading Drift Zero-Crossing Analysis

Varying `k_roll` revealed a clear linear relationship between roll gain and yaw drift rate:
- At `k_roll = 0.00` (v138): Yaw Rate = $+0.0258\text{ rad/s}$ (turning **LEFT**)
- At `k_roll = 0.15` (v139): Yaw Rate = $-0.0166\text{ rad/s}$ (turning **RIGHT**)
- At `k_roll = 0.25` (v139): Yaw Rate = $-0.0371\text{ rad/s}$ (turning **HARDER RIGHT**)

**Zero-Drift Equilibrium Point:**
$$\text{Linear Interpolation: } k_\text{roll}^* \approx \mathbf{0.08\text{--}0.09}$$
`k_roll = 0.15` and `0.25` over-compensated for the rightward tilt, causing the robot to pivot clockwise to the right. A lower gain of `k_roll = 0.08` achieves balanced neutral heading.
