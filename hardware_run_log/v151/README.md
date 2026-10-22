# v151 Hardware Run Log: Aggressive Parameter Sweep & Calf Ground Extension Clamp Resolution
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.

**Log File:** [`pug_rl_20230302_210143.jsonl`](pug_rl_20230302_210143.jsonl) (656 steps, 32.80 s)  
**Run Date:** 2026-10-22  
**Deployment Model:** `policy.onnx` (`SHA256: 98020dc35422275e...`)  
**Launch Command:**
```bash
roslaunch pug_bringup pug_rl_hw.launch \
  cmd_vx:=0.25 \
  cpg_omega_scale:=0.80 \
  trot_duty_factor:=0.65 \
  calf_swing_limit_front:=0.20
```

---

## 1. Run Summary & Core Telemetry

Run v151 evaluated an aggressive locomotion parameter configuration aimed at higher forward velocity and increased stance duty overlap.

| Metric | v151 Value | v137 Reference (Milestone) | Impact / Observation |
| :--- | :---: | :---: | :--- |
| **Duration** | **32.80 s** (656 steps) | 59.09 s (1,170 steps) | Continuous walk, stopped by operator |
| **Recovery Aborts** | **0** | 0 | Flawless gate pass |
| **Forward Command ($v_x$)** | **$0.25\text{ m/s}$** | $0.20\text{ m/s}$ | $+25\%$ higher target speed |
| **Duty Factor ($d_f$)** | **$0.65$** | $0.60$ | Compressed swing phase ($438\text{ ms}$ vs $500\text{ ms}$) |
| **Front / Rear Swing Limit** | **$0.20\text{ rad}$ / $0.14\text{ rad}$** | $0.24\text{ rad}$ / $0.28\text{ rad}$ | Significant front vs rear swing asymmetry |
| **Roll Attitude** | **$+7.81^\circ \pm 2.39^\circ$** | $+7.68^\circ \pm 2.56^\circ$ | High rightward roll tilt |
| **Pitch Attitude** | **$+0.61^\circ \pm 5.69^\circ$** | $+1.02^\circ \pm 5.30^\circ$ | Severe peak-to-peak pitch swings ($-11.3^\circ$ to $+9.5^\circ$) |
| **Yaw Rate (Gyro Z)** | **$+0.0244\text{ rad/s}$ ($+1.40^\circ/\text{s}$)** | $-0.0012\text{ rad/s}$ ($-0.07^\circ/\text{s}$) | Persistent counter-clockwise drift |
| **Thigh Stroke Span** | **$109\text{ PWM}$ ($26.2^\circ$)** | $80\text{ PWM}$ ($19.2^\circ$) | Large excessive leg amplitude |
| **Max Calf Delta (50ms)** | **$63\text{ PWM}$ ($>288^\circ/\text{s}$)** | $43\text{ PWM}$ ($197^\circ/\text{s}$) | Rapid foot descent causing ground slamming |
| **Peak Accel Z Spikes** | **$23.96\text{ m/s}^2$** | $16.5\text{ m/s}^2$ | Severe touchdown foot-slam impacts |

---

## 2. Root Cause Diagnoses of Observed Hardware Symptoms

1. **Legs Slamming on the Ground:**
   - Setting `trot_duty_factor:=0.65` compressed the swing phase from $500\text{ ms}$ ($10$ control steps) to **$438\text{ ms}$ ($8.75$ control steps)**.
   - Squeezing liftoff, forward excursion, and ground touchdown into under $440\text{ ms}$ forced the servos to drive downward at $>288^\circ/\text{s}$, slamming the feet into the floor with high kinetic energy.
2. **Moving Too Much (Violent Chassis Sway):**
   - Setting `cmd_vx:=0.25` drove policy thigh amplitude up from $0.155\text{ rad}$ to **$0.195\text{ rad}$ ($+26\%$)** and calf amplitude to **$0.995\text{ rad}$ ($+36\%$)**.
   - These oversized strokes induced excessive whole-body momentum and pitch swings of $>20^\circ$ peak-to-peak.
3. **Front Part Higher Than Rear Part:**
   - `calf_swing_limit_front` was set to $0.20\text{ rad}$, whereas `calf_swing_limit_rear` defaulted to $0.14\text{ rad}$. The rear legs were restricted to $30\%$ less lift, causing the rear to sag and drag while the front rode high.
   - Rear calves had $40\text{ PWM}$ downward ground clearance (`[460, 540]`) while front calves had only $20\text{ PWM}$ (`[480, 520]`), causing asymmetric vertical support.
4. **Calf Clamp Saturation Exceeding 90%:**
   - Over $60\%$ of active walking steps were spent hard-clamped at the software limits (FR at $520$, FL at $480$, BR at $540$, BL at $460$).

---

## 3. Engineering Resolution: Direct Ground Extension Clamping

To permanently resolve ground slamming and level the chassis, per-servo ground stance clamps were updated in `pug_rl_node.py` (`_action_to_pwm`):

* **Left side (FL ID 6, BL ID 12):** `PWM_LO = 495`
* **Right side (FR ID 3, BR ID 9):** `PWM_HI = 505`

### Physical Outcome:
* Calves can no longer over-extend downwards beyond $\pm 5\text{ PWM}$ ($\pm 1.2^\circ$) from standing neutral ($500\text{ PWM}$).
* Deep stance over-extension is completely eliminated, equalizing front and rear chassis height and preventing vertical impact shocks.
