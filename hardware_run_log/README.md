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


---

## 🛠️ Key Telemetry Metrics Logged (`.jsonl`)
- `imu`: `roll_deg`, `pitch_deg`, `yaw_deg`, `quat`
- `gyro`: `x`, `y`, `z` (rad/s)
- `accel_raw`: `x`, `y`, `z` (g)
- `vel_est`: `x`, `y`, `z` (m/s)
- `joints`: `pos`, `vel`, `cmd`, `cmd_hw` for all 12 joints
- `pwm_cmd`, `pwm_actual`, `pwm_delta`, `pwm_range` (per servo ID 1–12)
- `action`: `raw`, `delta_thigh`, `delta_hip`, `alpha_raw`, `saturation_frac`
- `cpg`: `gait_alpha_blended`, `omega_rad_s`, `freq_hz`, `theta_per_leg`
- `latency_ms`: `inference`, `step`, `step_gap`
- `recovery_mode`: `boolean`
