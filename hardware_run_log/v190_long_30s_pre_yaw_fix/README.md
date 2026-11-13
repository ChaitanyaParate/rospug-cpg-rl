# v190 — 30-Second Baseline Run Before Yaw Fix (`trial106`)

- **Log:** `pug_rl_arm1_seed_2026_trial106_20230302_210353.jsonl` (600 steps, 30.0 s; `walk 41..600`, 560 steps)
- **Changes:** Persisted v189 gait/trim defaults in `pug_rl_node.py`, `pug_rl_hw.launch`, and `pug_highlevel_nav.launch` (`yaw_trim=0.0`, no closed-loop yaw controller yet; `batt=12036 mV`).
- **Telemetry (`step > 40`):**
  - `roll_deg`: `+1.88° ± 2.77°` (`[-3.9° .. +7.7°]`)
  - `pitch_deg`: `-2.59° ± 2.35°` (`[-7.5° .. +2.6°]`)
  - `yaw_deg`: `+25.82° ± 15.35°` (`[-0.8° .. +55.8°]`, end `+52.35°`)
  - Mean Hip PWM (`ID 1/4/7/10`): `501.3 / 503.1 / 497.1 / 495.8`
  - Mean Calf PWM (`ID 3/6/9/12`): `520.5 / 479.9 / 519.9 / 480.5`
  - `recoveries=0`.
- **Outcome:** Confirmed rock-solid pitch/roll over 30s (`~1.7°/s` uncompensated CCW yaw drift -> next: startup Z-gyro calibration + closed-loop heading/rate yaw controller).

