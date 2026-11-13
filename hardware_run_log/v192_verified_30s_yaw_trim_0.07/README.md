# v192 — Verified 30-Second Production Baseline (`yaw_trim=-0.07`) (`trial108`)

- **Log:** `pug_rl_arm1_seed_2026_trial108_20230302_211435.jsonl` (600 steps, 30.0 s; `walk 41..600`, 560 steps)
- **Changes:** Tuned feedforward `yaw_trim=-0.07` with closed-loop heading-hold (`k_yaw_heading=0.80`) and `0.45 s`-LPF rate damping (`k_yaw_rate=0.40`), `cmd_vx=0.20`, `trot_period_s=1.25`, `trot_duty_factor=0.66`, `calf_scale_rear=0.72`, `calf_swing_limit_front=0.30`, `calf_swing_limit_rear=0.28`, `calf_stance_pwm_margin=12.0`, `thigh_offset_trim_front=-0.10`, `thigh_offset_trim_rear=-0.16`, `k_roll=0.35`, `enable_recovery_gate=False`, `batt=11815 mV`.
- **Telemetry (`step > 40`):**
  - `yaw_deg`: **`+1.66° ± 1.68°`** (`[-3.09° .. +5.74°]`, end **`+1.36°`**) vs `+52.35°` in v190 (`trial106`).
  - `roll_deg`: **`-0.22° ± 2.75°`** (`[-5.70° .. +5.60°]`).
  - `pitch_deg`: **`-3.01° ± 2.38°`** (`[-7.43° .. +2.24°]`).
  - Mean Hip PWM (`ID 1/4/7/10`): `497.8 / 501.2 / 500.8 / 497.9`.
  - Mean Calf PWM (`ID 3/6/9/12`): `520.5 [475..536] / 480.0 [464..527] / 519.7 [472..536] / 480.5 [464..530]`.
  - Mean Thigh PWM (`ID 2/5/8/11`): `312.4 [261..362] / 686.7 [629..745] / 300.6 [250..352] / 698.4 [639..757]`.
  - `yaw_fb mean`: `-0.0180 rad/s`
  - **Timing & Safety:** Monotonic loop dt `50.00 ms` mean (`[49.27..50.88] ms`), `loop_start_to_command_publish_end` ~`8.12 ms`, `action_sat=0.00%`, `recoveries=0`.
- **Status:** Verified production baseline persisted in `pug_rl_node.py`, `pug_rl_hw.launch`, and `pug_highlevel_nav.launch`.

