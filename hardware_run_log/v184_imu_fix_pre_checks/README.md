# v184 — IMU `+90° CCW` Axis Fix Pre-Checks (`trial99` & `trial100`)

Initial sanity checks immediately after deploying `_raw_imu_xy_to_ros(x, y) -> (-y, x)`, rotated `IMU_GYRO_BIAS`/`IMU_ACCEL_BIAS`, `min(0.015, self._dt)` servo move duration, and `calf_stance_pwm_margin=10.0` (`deploy_sha: caeaaa223f7a`, policy `cb35c235`).

## Runs
1. **`pug_rl_arm1_seed_2026_trial99_20230302_212434.jsonl`** (120 steps, 6.0 s; `cmd_vx=0.0`, `recovery_gate_enabled=True`, `batt=11805 mV`)
   - Stationary stance check (`step > 40`): hips locked at `500.0`, calves at `524 / 476 / 523 / 476`, thighs at `314 / 686 / 314 / 686`; `roll=-5.61° ± 5.05°`, `pitch=+8.00° ± 5.10°`, `yaw=+2.37° ± 1.55°` (end `+1.78°`), `recoveries=0`.
2. **`pug_rl_arm1_seed_2026_trial100_20230302_205933.jsonl`** (86 steps, 4.3 s; `cmd_vx=0.20`, `recovery_gate_enabled=False`, `batt=11992 mV`)
   - Short aborted forward walk check (`walk=46`): `roll=+1.77° ± 5.02°`, `pitch=-7.24° ± 3.93°`, `yaw=+0.18° ± 3.03°` (end `-2.76°`), hips `[500.4, 502.4, 498.1, 496.3]`, `recoveries=0`.

