# Hardware Run: v28_cpg_only
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.


## Observation
The robot stood up perfectly flat, but the moment the RL loop took over (Step 1), the legs "snapped", looking like a neutral stance error.

## Root Cause
The startup sequence `NEUTRAL_STAND` targeted `default_joint_pos` (which contains Isaac Lab's -0.15 rad thigh offset, sending thighs to PWM 664/336). However, the EMA smoothing array `_pwm_cmd_prev` was initialized to the *physical* zeros (700/300). On Step 1, the EMA algorithm blended the two, causing an instantaneous 20-PWM snap on the thighs before the policy even output an action.

## Fix
Seeded `_pwm_cmd_prev` dynamically using the exact `pwm_vals` sent during the standup write, completely eliminating the Step 1 discontinuity.
