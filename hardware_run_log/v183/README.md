# v183 — First `arm1_omni_rear_swing_seed_2026` (`model_2000.pt`) Hardware Trial (Pre-Fix)

- **Log:** `pug_rl_arm1_seed_2026_trial1_20230302_210057.jsonl` (389 steps, 19.5 s; `walk 41..389`, 349 steps)
- **Policy:** `cb35c235` (`arm1_omni_rear_swing_seed_2026/model_2000.pt`)
- **Config:** `trot_period_s=1.25`, `trot_duty_factor=0.60`, `calf_scale_rear=1.0`, `calf_swing_limit_front=0.30`, `calf_swing_limit_rear=0.50`, `calf_stance_pwm_margin=5.0`, `thigh_offset_trim_front=-0.05`, `thigh_offset_trim_rear=-0.10`, `cmd_vx=0.20`, `recovery_gate_enabled=False`, `battery_voltage_mv_start=12282.0`
- **Telemetry (`step > 40`):**
  - `roll_deg`: `+12.56° ± 3.89°` (`[+0.10° .. +19.02°]`)
  - `pitch_deg`: `-0.95° ± 7.25°` (`[-16.92° .. +10.69°]`)
  - `yaw_deg`: `+6.37° ± 6.13°` (`[-7.2° .. +19.6°]`, end `+4.77°`)
  - Mean Hip PWM (`ID 1/4/7/10`): `515.1 / 517.1 / 484.5 / 482.2`
  - Mean Calf PWM (`ID 3/6/9/12`): `511.3 [467..529] / 488.3 [471..534] / 505.6 [440..529] / 496.6 [471..564]`
  - `recoveries=0`
- **Diagnosis:** Revealed a `+90°` IMU XY axis rotation error (physical pitch oscillations leaked into ROS `roll`, driving spurious `K_ROLL = 0.35` lateral hip compensation up to `~517 / 482 PWM`), rear calf stance over-extension (`564 PWM` on BL swing/stance asymmetry), and backward pitch squat.

