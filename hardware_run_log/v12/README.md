# Run v12
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.


## Observations
- The robot managed to boot and run the policy.
- However, the calves were observed to be dragging rather than lifting cleanly.

## Analysis
- Analysis of the PWM ranges showed `CALF_AMP` was sending very small PWM spans to the calf servos (around 70 PWM).
- The `CALF_AMP` is `0.90 rad`, scaled down by `HW_CALF_SCALE=0.4` to `0.36 rad`. 
- The physical four-bar linkage on the calves has a non-linear mechanical advantage. A linear scaling (`RAD_TO_PWM`) was severely dampening the rotation.

## Next Steps
- Implement an experimental fix: boost `CALF_RAD_TO_PWM` by 2.0x to overcome the linkage mechanical loss and achieve the simulated 20.6 degree lift.
