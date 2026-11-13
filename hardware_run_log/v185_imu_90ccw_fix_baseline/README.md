# v185 — IMU `+90° CCW` Rotation & 15 ms Move-Duration Baseline (`trial101`)

- **Log:** `pug_rl_arm1_seed_2026_trial101_20230302_210037.jsonl` (507 steps, 25.4 s; `walk 41..507`, 467 steps)
- **Changes:** Fixed IMU frame via `_raw_imu_xy_to_ros(x, y) -> (-y, x)` + rotated `IMU_GYRO_BIAS`/`IMU_ACCEL_BIAS`, reduced servo move duration to `min(0.015, self._dt)`, raised `calf_stance_pwm_margin=10.0`, `recovery_gate_enabled=False`, `batt=11889 mV`.
- **Telemetry (`step > 40`):**
  - `roll_deg`: `-0.06° ± 8.07°` (`[-14.1° .. +13.6°]`) — static `+12.56°` roll lean eliminated!
  - `pitch_deg`: `-13.52° ± 4.53°` (`[-20.3° .. +0.7°]`) — exposed severe rear squat / pitch-up lean.
  - `yaw_deg`: `-50.08° ± 35.10°` (`[-118.3° .. +8.4°]`, end `-118.35°`).
  - Mean Hip PWM (`ID 1/4/7/10`): `497.5 / 500.4 / 499.8 / 497.4` (centered!).
  - Mean Calf PWM (`ID 3/6/9/12`): `514.6 [467..534] / 486.0 [466..534] / 506.9 [436..534] / 493.3 [466..566]`.
  - `recoveries=0`.
- **Next:** Attenuate over-active rear calf swing (`calf_scale_rear`, `calf_swing_limit_rear`) and shift front thighs rearward (`thigh_offset_trim_front`) to cure rear squat and roll oscillation.

