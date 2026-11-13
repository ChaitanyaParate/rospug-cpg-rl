# v187 — Duty Factor (`0.66`) & Rear Swing Limit (`0.28`) Stabilization (`trial103`)

- **Log:** `pug_rl_arm1_seed_2026_trial103_20230302_210929.jsonl` (206 steps, 10.3 s; `walk 41..206`, 166 steps)
- **Changes:** `trot_duty_factor=0.66` (from `0.60`), `calf_swing_limit_rear=0.28` (from `0.34`), `batt=11712 mV`.
- **Telemetry (`step > 40`):**
  - `roll_deg`: `+0.08° ± 2.80°` (`[-5.8° .. +6.3°]`) — dramatic roll stabilization!
  - `pitch_deg`: `-4.92° ± 2.59°` (`[-9.6° .. +0.3°]`) — steady pitch cut further from `-7.42°` to `-4.92°`.
  - `yaw_deg`: `+5.45° ± 6.14°` (`[-4.7° .. +15.9°]`, end `+12.99°`).
  - Mean Hip PWM (`ID 1/4/7/10`): `499.1 / 500.7 / 499.5 / 498.3`.
  - Mean Calf PWM (`ID 3/6/9/12`): `519.9 / 481.3 / 518.3 / 481.1`.
  - `recoveries=0`.

