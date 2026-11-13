# v188 — Thigh Trim Ablation (`front=-0.15, rear=-0.05`, Rejected) (`trial104`)

- **Log:** `pug_rl_arm1_seed_2026_trial104_20230302_205907.jsonl` (102 steps, 5.1 s; `walk 41..102`, 62 steps)
- **Changes:** Tested `thigh_offset_trim_front=-0.15`, `thigh_offset_trim_rear=-0.05` (`batt=12154 mV`).
- **Telemetry (`step > 40`):**
  - `roll_deg`: `+0.21° ± 2.90°` (`[-6.0° .. +6.0°]`)
  - `pitch_deg`: `-3.95° ± 3.11°` (`[-9.9° .. +1.3°]`, steady-state `77..101` degraded to `-5.87°` vs `-4.95°` in v187)
  - `yaw_deg`: `+2.93° ± 3.39°` (`[-1.7° .. +11.6°]`, end `+11.65°`)
  - `recoveries=0`.
- **Outcome:** Stopped early; rejected `front=-0.15, rear=-0.05` in favor of pulling rear thighs further back (`-0.16`) while restoring `front=-0.10`.

