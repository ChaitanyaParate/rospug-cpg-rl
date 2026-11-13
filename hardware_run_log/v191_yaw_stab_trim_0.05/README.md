# v191 — Closed-Loop Yaw Stabilization + `yaw_trim=-0.05` (`trial107`)

- **Log:** `pug_rl_arm1_seed_2026_trial107_20230302_211240.jsonl` (300 steps, 15.0 s; `walk 41..300`, 260 steps)
- **Changes (`deploy_sha: dd5864054519`):** Added startup residual Z-gyro bias calibration (`_imu_gyro_z_bias`) & stand-up yaw zeroing (`_yaw_hold_target`), plus `_compute_effective_yaw()` (`yaw_trim=-0.05`, `k_yaw_heading=0.80`, `k_yaw_rate=0.40` on `0.45 s` LPF gyro Z; `obs[2]` kept equal to raw `cmd_yaw`). `batt=11840 mV`.
- **Telemetry (`step > 40`):**
  - `roll_deg`: `-0.95° ± 2.73°` (`[-7.5° .. +4.7°]`)
  - `pitch_deg`: `-3.91° ± 2.40°` (`[-8.5° .. +0.8°]`)
  - `yaw_deg`: `+1.51° ± 1.80°` (`[-2.0° .. +4.9°]`, end `+3.86°`) — end yaw drift cut from `+30.03°` (v189) to `+3.86°`!
  - `yaw_fb mean`: `-0.0180 rad/s`
  - Mean Hip PWM (`ID 1/4/7/10`): `496.8 / 500.5 / 501.9 / 498.6`
  - Mean Calf PWM (`ID 3/6/9/12`): `520.5 / 479.7 / 519.9 / 480.5`
  - `recoveries=0`.

