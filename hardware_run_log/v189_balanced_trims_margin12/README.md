# v189 — Balanced Thigh Trims (`-0.10 / -0.16`) & Margin `12.0` (`trial105`)

- **Log:** `pug_rl_arm1_seed_2026_trial105_20230302_210013.jsonl` (300 steps, 15.0 s; `walk 41..300`, 260 steps)
- **Changes:** `thigh_offset_trim_front=-0.10`, `thigh_offset_trim_rear=-0.16`, `calf_stance_pwm_margin=12.0` (`536 R / 464 L`), `batt=12095 mV`.
- **Telemetry (`step > 40`):**
  - `roll_deg`: `+1.12° ± 2.76°` (`[-4.9° .. +6.8°]`)
  - `pitch_deg`: `-4.42° ± 2.33°` (`[-8.5° .. +0.7°]`)
  - `yaw_deg`: `+15.04° ± 8.39°` (`[-0.5° .. +30.0°]`, end `+30.03°`)
  - Mean Hip PWM (`ID 1/4/7/10`): `500.5 / 502.2 / 498.2 / 496.9`
  - Mean Calf PWM (`ID 3/6/9/12`): `520.5 [475..536] / 479.7 [464..526] / 520.1 [473..536] / 480.4 [464..530]`
  - `recoveries=0`.
- **Outcome:** Smooth 15s gait with balanced pitch/roll; exposed remaining progressive CCW yaw drift (`+30.03°` over 15s).

