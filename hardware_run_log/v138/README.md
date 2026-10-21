# v138 Hardware Run Log: New Model Evaluation, Roll Tilt & Left Heading Drift Analysis
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.

**Log File:** [`pug_rl_20230302_211130.jsonl`](pug_rl_20230302_211130.jsonl)  
**Run Date:** 2026-10-21  
**Deployment Model:** New `policy.onnx` (`SHA256: 98020dc35422275e0883464ff7e13acba67fdb261c20f1cd2bfdde3e5e3d2232`)  
**Velocity Estimator:** `ve_best_scripted.onnx` (`SHA256: c50899de0793e0ecf0a9eb10f79f34b90aec8ff450ab5db8fb426478e80fd09b`)

---

## 1. Run Summary & Core Metrics

Run v138 evaluated the freshly exported RL policy model on hardware under standard 20 Hz loop timing.

| Metric | v138 Value | v137 Reference | Impact / Observation |
| :--- | :---: | :---: | :--- |
| **Duration** | **31.65 s** (634 steps) | 59.09 s (1,170 steps) | Continuous walk, stopped manually by operator |
| **Recovery Aborts** | **0** | 0 | Perfect stability gate clearance (`recovery_mode: false`) |
| **Battery Start** | **12.02 V** (12,022 mV) | 11.90 V | Healthy operating voltage |
| **Forward Velocity ($v_x$)** | **$+0.183\text{ m/s} \pm 0.27$** | $+0.084\text{ m/s}$ | **+118% faster forward progression** (tracks $0.20\text{ m/s}$ target) |
| **Lateral Velocity ($v_y$)** | $+0.0011\text{ m/s}$ | $+0.0138\text{ m/s}$ | Zero lateral slip predicted by neural VE |
| **Roll Attitude** | **$+6.90^\circ \pm 2.94^\circ$** (peak $+12.76^\circ$) | $+7.68^\circ \pm 2.56^\circ$ | Persistent rightward chassis lean (`roll_comp_gain = 0.0`) |
| **Pitch Attitude** | **$+0.31^\circ \pm 5.34^\circ$** | $+1.02^\circ \pm 5.30^\circ$ | Level pitch trim |
| **Gyro Z (Yaw Rate)** | **$+0.0258\text{ rad/s}$ ($+1.48^\circ/\text{s}$)** | $-0.0012\text{ rad/s}$ ($-0.07^\circ/\text{s}$) | **Strong counter-clockwise (left) yaw drift** |
| **Integrated Yaw Turn** | **$+46.8^\circ$ left** | $-3.92^\circ$ right | Robot turned $\approx 47^\circ$ to the left over 31.65 s |

---

## 2. Left Drift Root Cause Analysis

Quantitative inspection of the v138 log isolates four contributing factors to the left heading drift:

### A. New Model Commands Significantly Larger Amplitudes
The new policy drives the quadruped with markedly higher stroke energy:
- **Calf Amplitude:** Jumped from $0.73\text{ rad}$ ($41.8^\circ$) in v137 to **$0.98\text{ rad}$ ($56.1^\circ$)** in v138 (+34%).
- **Thigh Amplitude:** Jumped from $0.155\text{ rad}$ ($8.9^\circ$) in v137 to **$0.190\text{ rad}$ ($10.9^\circ$)** in v138 (+22%).
- While this successfully drove forward speed $v_x$ up to $0.183\text{ m/s}$, the larger stroke exacerbated any mechanical and stance loading asymmetries.

### B. Persistent Rightward Roll Tilt (+6.90° sustained) & Unbalanced Ground Loading
- `roll_comp_gain` was set to `0.0` (due to the `K_ROLL = 0.0` ablation test).
- With zero roll compensation, the robot tilted $+6.90^\circ$ rightward (projected gravity $g_y = -0.1276$).
- **Physical Consequence:** Center of mass shifted over the right-side feet. The right legs experienced elevated normal force and ground traction, while the left legs experienced unloading and foot slippage. The right-side drive acted as a rotational pivot, creating a positive yaw torque ($\tau_z > 0$) steering the chassis continuously to the **left**.

### C. Artificial Stance Clamping on Front Calves
Under the larger $0.98\text{ rad}$ calf amplitude commanded by the new model:
- **FR Calf (ID 3):** Commanded into its $520\text{ PWM}$ ground clamp for **51.7%** of the run.
- **FL Calf (ID 6):** Commanded into its $480\text{ PWM}$ ground clamp for **52.5%** of the run.
- Artificially truncating front calf extension to a 20 PWM window while rear legs had 40 PWM clearance caused asymmetric foot strike and drag dynamics.
- *(Note: These software clamps in `pug_rl_node.py` L2059–L2086 have now been reverted to full physical limits with 30 PWM safety buffer).*

### D. Thigh Forward Bias Asymmetry
- FR thigh reached $324.5\text{ PWM}$ ($+24.5$ forward from neutral 300).
- FL thigh reached $682.0\text{ PWM}$ ($+18.0$ forward from neutral 700).
- BL thigh reached $674.8\text{ PWM}$ ($+25.2$ forward from neutral 700).
- BR thigh reached $317.0\text{ PWM}$ ($+17.0$ forward from neutral 300).
- Diagonal pair (FR + BL) exhibited $\sim 1.5^\circ\text{--}2.0^\circ$ greater forward stroke than (FL + BR), producing an alternating yaw moment biased counter-clockwise.

---

## 3. Real-Time Loop Timing & Jitter Profile

Derived directly from monotonic clock timestamps:

| Timing Metric | Mean | Median | P95 | Min | Max |
| :--- | :---: | :---: | :---: | :---: | :---: |
| **Loop-Start Interval** | **$50.00\text{ ms}$** | **$50.00\text{ ms}$** | **$52.67\text{ ms}$** | $39.26\text{ ms}$ | $60.87\text{ ms}$ |
| **Inference Latency** | **$0.44\text{ ms}$** | **$0.43\text{ ms}$** | **$0.46\text{ ms}$** | $0.38\text{ ms}$ | $13.86\text{ ms}$ |

- Zero missed deadlines ($>100\text{ ms}$).
- Velocity Estimator history buffer remained primed throughout the active policy phase (614/614 active steps fed by `neural_ve`).

---

## 4. Remediation Steps Implemented & Recommended

1. **Reverted Calf PWM Limits:** Reverted lines 2059–2086 of `pug_rl_node.py` to the original full physical limits with $\pm 30\text{ PWM}$ buffer (`[340, 690]` for FR, `[370, 660]` for FL, `[345, 650]` for BR, `[355, 620]` for BL), eliminating the 52% stance saturation.
2. **Re-enable Roll Compensation:** Pass `~k_roll: 0.25` (or 0.20–0.40) in `pug_rl_hw.launch` to level the chassis dynamically, eliminating the $+6.9^\circ$ rightward roll tilt and evening out ground contact forces across left and right legs.
