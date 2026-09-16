# Hardware Run Log Index

Telemetry logs and iteration summaries from physical deployment testing of the **Hiwonder ROSpug** quadruped.

---

## 📈 Version Iteration Summary

| Version | Log File | Key Issue Identified | Fixes Applied | Result / Outcome |
|---|---|---|---|---|
| **[v2](./v2/README.md)** | `pug_rl_20230302_211339.jsonl` | Ghost Actuator Bug (50% scale), Inverted thigh signs, missing `default_joint_pos` | Set native CPG amplitudes, fixed thigh signs, added neutral joint offsets | Baseline run; unstable backflips |
| **[v3](./v3/README.md)** | `pug_rl_20230302_215941.jsonl` | `vz` gravity leak (-1.5 m/s stuck), IMU gyro vibration (42 rad/s mean), yaw torque | Zeroed `lin_vel[2]`, added `GYRO_CLIP = 15`, added stuck-servo protection | **57s run with 0 falls**; twitching/turning in place |
| **[v4](./v4/README.md)** | `pug_rl_20230302_210927.jsonl` | Residual velocity on recovery exit, hardcoded duty factor, inverted `K_ROLL` | Zeroed velocity on recovery exit, restored trot dynamic duty factor, corrected `K_ROLL` | 95s run; frequent recovery triggers (~0.75s) and foot drag |
| **[v5](./v5/README.md)** | `pug_rl_20230302_210226.jsonl` | IMU Y-accel bias (+0.589 m/s² -> `vy_est` drift -> sideways gait), 20° roll gate too tight | Zeroed `lin_vel[1]` (`vy`), raised `recovery_roll_thresh` from 20° to 30° | Improved trot roll tolerance; still sideways spin |
| **[v6](./v6/README.md)** | `pug_rl_20230302_210136.jsonl` | `GYRO_CLIP=15` passed 5x training max (step 12 panic fall), `gyro_thresh=80` chatter false triggers, `vx_est` gravity leak | Lowered `GYRO_CLIP` to 5.0, raised `gyro_thresh` to 200, zeroed `lin_vel[0]` (`vx`) | Step 12 fall root-caused & fixed |
| **[v7](./v7/README.md)** | `pug_rl_20230302_210128.jsonl` | `HIP_SIGN` inversion between sim (`lf=+1,rb=-1`) and hw (`lf=-1,rb=+1`) causing permanent yaw torque (−1.05) | Corrected `HIP_SIGN` in `visualize_gaits.py` to match Isaac Lab `cpg.py` | **21s clean run**, saturation dropped to 5.2%; sim-to-real hip sign bug resolved |
| **[v8](./v8/README.md)** | `pug_rl_20230302_210417.jsonl` | `_action_to_pwm` used `+(ctrl)` for BR/BL hips but `-(ctrl)` for FL/FR — combined with `HIP_SIGN lb=-1,rb=-1`, all 4 hips pushed the same direction = **crab walk** | Changed `pwm[BR_hip]` and `pwm[BL_hip]` from `+(ctrl)` to `-(ctrl)` in `pug_rl_node.py` | Crab walk root-caused; net yaw torque unchanged at −1.02 |
| **v23-v27** | `pug_rl_20230302_210430.jsonl`... | Explosive startup behavior, extreme thigh swings, immediate recovery on boot | Lowered `HW_THIGH_SCALE` from 2.8 to 0.90, added 1s IMU settle time, temporarily disabled `K_ROLL` | Explosive thigh swings resolved; robot stood but IMU bias calibration failed due to timing |
| **v28-v29** | `pug_rl_20230302_214712.jsonl`... | Neutral stand error (thighs mapping to 664/336), 100+ PWM hip reading offsets | Restored `NEUTRAL_STAND = default_joint_pos` to match RL obs baseline, verified hip encoder offsets | Proven that hip neutrals are correct (500) but encoders are physically offset. Restored step-1 baseline. |
| **[v51](./v51/README.md)** | `pug_rl_20230302_210210.jsonl` | `model_4000` deploy. Robot circled right, severe hip L/R asymmetry | Deployed new policy | L/R asymmetry exploit survived retraining. Rear hips stuck at −1.0. |
| **[v52](./v52/README.md)** | `pug_rl_20230302_210239.jsonl` | Rear-right knee drag (`rb_calf` maxed at +0.634) | Lowered `HIP/THIGH_DELTA_SCALE` | Still circled. Discovered knee drag caused by oversized calf boost. |
| **[v53](./v53/README.md)** | `pug_rl_20230302_210210.jsonl` | Circling persists despite caps | ±0.65 rear-hip cap, calf boost 1.65→1.30 | Circling unchanged (mean −0.74). Isaac Lab retraining required (`rew_yaw_drift=-30`, `rew_hip_asym=-1.0`). |
| **[v54](./v54/README.md)** | `pug_rl_20230302_210247.jsonl` | 9 recoveries triggered by `gyro_mag>80` from STM32 crosstalk | Root-caused false triggers to bus chatter | Queued 3-sample per-axis median filter for gyro. |
| **[v55](./v55/README.md)** | `pug_rl_20230302_210130.jsonl` | 7 recoveries triggered by servo desync gate from oscillatory hip saturation | Added median filter (`_ingest_gyro()`), extended hip cap, added rate-limiter, raised desync threshold | Gyro filter works (no gyro triggers). New root cause: servo desync tracking error. |
| **[v56](./v56/README.md)** | `pug_rl_20230302_210114.jsonl` | 6 recoveries. Deployment caps unable to break learned policy attractor | Mitigations applied | **Retraining queued (Run 43)** with strong `hip_action_l2` and `hip_action_rate` penalties. |
| **[v62](./v62/README.md)** | `pug_rl_20230302_210344.jsonl` | Left circling; net positive hip bias driving left turn | Analysis of diagonal asymmetry (Diag A vs Diag B) | Investigation initiated into diagonal leg imbalance. |
| **[v63](./v63/README.md)** | `pug_rl_20230302_210235.jsonl` | Severe limping; Diag A over-actuating, Diag B dragging | Identified imbalance as root cause of circling | Retraining queued (Run 45.1) with `-6.0` diagonal asymmetry penalty. |
| **[v64](./v64/README.md)** | `pug_rl_20230302_210443.jsonl` | Thighs balanced, but calves saturated. Persistent right-side hardware offset (+12 PWM on FR/BR calves). | Applied direct +12.0 PWM offset correction to `FR_calf` and `BR_calf` in `pug_rl_node.py` | Hardware mechanical lag mitigated. Ready for v65 test. |

---

## 🛠️ Key Telemetry Metrics Logged (`.jsonl`)
- `imu`: `roll_deg`, `pitch_deg`, `yaw_deg`, `quat`
- `gyro`: `x`, `y`, `z` (rad/s)
- `accel_raw`: `x`, `y`, `z` (g)
- `vel_est`: `x`, `y`, `z` (m/s)
- `joints`: `pos`, `vel`, `cmd`, `cmd_hw` for all 12 joints
- `pwm_cmd`, `pwm_actual`, `pwm_delta`, `pwm_range` (per servo ID 1–12). *Note: readbacks happen round-robin to preserve 30Hz loop speed.*
- `action`: `raw`, `delta_thigh`, `delta_hip`, `alpha_raw`, `saturation_frac`
- `cpg`: `gait_alpha_blended`, `omega_rad_s`, `freq_hz`, `theta_per_leg`
- `latency_ms`: `inference`, `step`, `step_gap`
- `recovery_mode`: `boolean`

## 🧠 Important Hardware Nuances Discovered
1. **Hip Servo Readbacks (Constant Deltas)**: Due to how the physical servo horns were mounted during assembly, the internal encoders for the hips have a fixed offset. Commanding `500` places the physical arm perfectly flat, but the readback returns `~395` (FR) or `~595` (FL/BR). This causes a constant `pwm_delta` of ~100 that is normal and is *not* a tracking error.
2. **Round-Robin Readbacks**: Hardware telemetry polls 1 servo per loop step. A full update of all 12 `pwm_actual` values takes 400ms (12 steps).
3. **IMU Bias & Startup**: The node relies on a 1.0s settle period during the initial standup to measure the static mounting bias of the IMU (`roll_bias`, `pitch_bias`) before entering the run loop, because the IMU board is physically tilted inside the chassis.
