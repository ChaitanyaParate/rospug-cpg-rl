# Run v14
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.


## Observations
- The robot boots properly and the new recovery telemetry is visible.
- However, the robot experiences a catastrophic "nosedive" immediately upon completing its first stride.
- The logs show a very clear pattern: Steps 1-9 are perfectly stable. At Step 10, pitch spikes to -12° and gyro hits 72 rad/s.
- The front legs are observed to be barely lifting and moving very little compared to the back legs.

## Analysis
- **Dead Code:** `HW_THIGH_SCALE = 0.5` was defined but never actually applied to `THIGH_AMP`. `THIGH_AMP` was still using the raw `cpg.py` value of 0.125 rad (7.2°).
- **Offset Dominance:** `FRONT_THIGH_OFFSET = 0.15 rad`. At stance, the CPG commanded `ctrl = ts * (THIGH_AMP * theta + FRONT_THIGH_OFFSET)`. With `ts = -1`, `theta = -1`, this resulted in `ctrl = 0.15 - 0.125 = +0.025 rad`. This means the front thighs were slightly shifted BACKWARD from the neutral stance, preventing them from extending forward properly.

## Fixes Implemented
- Fixed the dead code so `THIGH_AMP` and `CALF_AMP` are actually scaled by `HW_THIGH_SCALE` and `HW_CALF_SCALE`.
- Increased `HW_THIGH_SCALE` from 0.5 to 0.8 to provide `THIGH_AMP = 0.20 rad` (11.5°), intending to give more forward clearance.
