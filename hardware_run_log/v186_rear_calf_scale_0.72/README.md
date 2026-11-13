# v186 — Rear Calf Scale (`0.72`) & Swing Limit (`0.34`) Calibration (`trial102`)

- **Log:** `pug_rl_arm1_seed_2026_trial102_20230302_210307.jsonl` (209 steps, 10.5 s; `walk 41..209`, 169 steps)
- **Changes:** `calf_scale_rear=0.72` (from `1.0`), `calf_swing_limit_rear=0.34` (from `0.50`), `thigh_offset_trim_front=-0.10` (from `-0.05`), `batt=11776 mV`.
- **Telemetry (`step > 40`):**
  - `roll_deg`: `+1.42° ± 4.73°` (`[-8.2° .. +10.4°]`) — roll std nearly halved (`8.07° -> 4.73°`).
  - `pitch_deg`: `-7.42° ± 3.70°` (`[-13.5° .. +0.8°]`) — pitch squat improved by `6.1°` (`-13.52° -> -7.42°`).
  - `yaw_deg`: `+6.37° ± 4.90°` (`[-2.7° .. +17.5°]`, end `+8.47°`).
  - Mean Hip PWM (`ID 1/4/7/10`): `500.1 / 502.7 / 497.9 / 495.8`.
  - Mean Calf PWM (`ID 3/6/9/12`): `514.5 / 487.2 / 512.2 / 487.2` (rear lift symmetrized with front).
  - `recoveries=0`.

