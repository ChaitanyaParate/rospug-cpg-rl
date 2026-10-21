# Run v67
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.


**Date:** 2023-03-02
**Log File:** `pug_rl_20230302_210219.jsonl`

### Observation
- Initial movement is very good, but the robot repeatedly tips over.
- The failure is not a gradual degradation; rather, it is a series of **five near-total tip-overs** that are evenly spaced throughout the 41-second run.
- **Recovery Mode** triggers at `t = 6.6s, 12.7s, 21.0s, 28.2s, and 38.3s`.
- The gaps between falls are `6.1s, 8.3s, 7.2s, 10.1s` (the gaps are actually trending slightly longer, not accelerating).
- Peak tilt per fall: `42.5°/-36.2°` (roll/pitch), `28.9°/-38.9°`, `45.4°/8.6°`, `31.5°/-37.2°`, `39.1°/-39.8°`. No monotonic worsening in severity is observed.

### Analysis & Discovery of GPO Beta Bug
- The cyclic nature of the failures (already present in the first 6.6s phase) prompted a deep-dive saturation analysis across this and previous runs.
- **Action Saturation:** The policy operates constantly at its limits (100% saturation spikes, ~50% mean saturation).
- **Root Cause (The GPO Beta Bug):** This continuous saturation left zero headroom for disturbance rejection. The policy was forced to train at extreme boundaries due to a mathematically fragile iteration calculation (`t`) in the Gompertz Policy Optimization (GPO) schedule within `rospug_env.py`. This caused the `beta` parameter to instantly jump to `1.0` or pin at `0.1`, completely collapsing the exploration curriculum.
- **Hardware Interaction:** Combined with the narrow 5.5 Hz actuator bandwidth, the unconstrained, saturated exploration caused phantom gyro noise to drive catastrophic cyclic failures.

### Next Steps / Fixes Applied
1. **GPO Beta Math Fix:** The `t` parameter calculation in `rospug_env.py` was made robust to environment transition logic to prevent schedule collapse.
2. **Actuator Tracking Penalty (Rule 9):** Added `rew_scale_joint_pos_err = -0.2` to explicitly penalize commanded vs. actual position tracking errors and force the policy to respect actuator bandwidth.
3. Queue retraining with these fixes and the new absolute PMTG architecture.
