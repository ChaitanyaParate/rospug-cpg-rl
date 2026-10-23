# v152 Hardware Run Log: Ground Extension Clamp Validation & Attitude Stabilization
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.

**Log File:** [`pug_rl_20230302_210209.jsonl`](pug_rl_20230302_210209.jsonl) (742 steps, 37.10 s)  
**Run Date:** 2026-10-23  
**Deployment Model:** `policy.onnx` (`SHA256: 98020dc35422275e...`)  
**Launch Command:**
```bash
roslaunch pug_bringup pug_rl_hw.launch \
  cmd_vx:=0.20 \
  cpg_omega_scale:=0.80 \
  trot_duty_factor:=0.60 \
  calf_swing_limit_front:=0.22 \
  calf_swing_limit_rear:=0.22 \
  k_roll:=0.08
```

---

## 1. Run Summary & Telemetry Comparison

Run v152 validated the symmetrical calf ground extension clamping limits (`PWM_LO = 495` on FL/BL, `PWM_HI = 505` on FR/BR) combined with calibrated nominal cadence ($0.80\text{ Hz}$, $T = 1.25\text{ s}$) and balanced swing limits ($0.22\text{ rad}$).

| Metric | v152 Value | v151 Baseline | v147 Uncompensated | Impact / Improvement |
| :--- | :---: | :---: | :---: | :--- |
| **Duration** | **37.10 s** (742 steps) | 32.80 s (656 steps) | 34.65 s (693 steps) | Steady continuous locomotion |
| **Recovery Aborts** | **0** | 0 | 0 | Flawless gate pass |
| **Roll Attitude** | **$+4.13^\circ \pm 1.61^\circ$** | $+7.81^\circ \pm 2.39^\circ$ | $+6.72^\circ \pm 2.08^\circ$ | **Roll tilt cut by ~47%; variance lowest recorded** |
| **Pitch Attitude** | **$-1.55^\circ \pm 2.20^\circ$** | $+0.61^\circ \pm 5.69^\circ$ | $-0.82^\circ \pm 3.84^\circ$ | **Pitch variance dropped by 61% (peak-to-peak halved)** |
| **Yaw Rate (Gyro Z)** | **$+0.0175\text{ rad/s}$ ($+1.00^\circ/\text{s}$)** | $+0.0244\text{ rad/s}$ ($+1.40^\circ/\text{s}$) | $+0.0497\text{ rad/s}$ ($+2.85^\circ/\text{s}$) | **65% reduction in native drift rate** |
| **Accel Spikes > 15 m/s²** | **7 (max 17.0 m/s²)** | 14 (max 23.96 m/s²) | 13 (max 20.2 m/s²) | **Foot-slam impacts dropped significantly** |
| **FR Calf (ID 3) Range** | `[454, 505] PWM` | `[459, 520] PWM` | `[450, 520] PWM` | Bounded to 505 ground clamp |
| **FL Calf (ID 6) Range** | `[495, 546] PWM` | `[480, 542] PWM` | `[480, 550] PWM` | Bounded to 495 ground clamp |
| **BR Calf (ID 9) Range** | `[470, 505] PWM` | `[470, 540] PWM` | `[470, 535] PWM` | Zero knee strikes, 35 PWM stroke |
| **BL Calf (ID 12) Range** | `[495, 530] PWM` | `[460, 530] PWM` | `[463, 530] PWM` | Zero knee strikes, 35 PWM stroke |

---

## 2. Root Cause Analysis of Remaining Symptoms

### A. Front-Right Leg Slamming on Touchdown
1. **Rightward Roll Tilt Bias (+4.13°):**
   - The chassis maintains a persistent $+4.13^\circ$ lean to the right.
   - At a track width of $150\text{ mm}$, this lowers the right hip pivot by $\approx 11\text{--}12\text{ mm}$ closer to the floor compared to the left hip pivot.
   - When the Front-Right leg descends during swing, the floor intercepts the foot earlier in its trajectory while downward velocity is still high.
2. **Asymmetric Swing Excursion:**
   - While the rear calves are constrained to 30 PWM counts of lift (`BR PWM_LO = 470`, `BL PWM_HI = 530`), `FR_calf (ID 3)` had an unconstrained lift limit (`PWM_LO = 340`).
   - In v152, FR lifted to $454\text{ PWM}$ and then plunged $51\text{ PWM counts}$ down to $505\text{ PWM}$.
   - All 7 impact spikes ($>15\text{ m/s}^2$) occurred exclusively on the FR + BL diagonal stance phase at the moment FR struck $505\text{ PWM}$.

### B. Residual Left Yaw Drift (+1.00°/s)
1. **Diagonal Thigh Force Couple:**
   - In v152, the Back-Left (BL) thigh drove at $+27.1\text{ PWM}$ forward, whereas the Back-Right (BR) thigh drove at $+17.0\text{ PWM}$ forward ($\Delta = 10.1\text{ counts}$ or $2.42^\circ$).
   - This diagonal thrust disparity continuously pushes the left rear forward, creating a steady counter-clockwise yaw moment.
2. **Roll-Gain Incomplete Compensation:**
   - With $k_\text{roll} = 0.08$, hip abduction is only $\pm 1.5\text{ PWM}$ ($\approx 0.36^\circ$).
   - Linear interpolation between $k_\text{roll} = 0.00$ ($+2.85^\circ/\text{s}$) and $k_\text{roll} = 0.08$ ($+1.00^\circ/\text{s}$) indicates the zero-drift equilibrium point is at $k_\text{roll}^* \approx \mathbf{0.12\text{--}0.14}$.
