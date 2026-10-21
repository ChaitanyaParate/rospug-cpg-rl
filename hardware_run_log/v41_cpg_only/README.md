### v41_cpg_only
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.


**Focus:** Debugging the persistent recovery loop after the v40 state-machine fixes.

**Observations:** 
Despite properly resetting the startup state machine, the robot continued to collapse into recovery mode every 30-50 steps even when physically leveled.

**Root Cause (The 500 Delta Bug):** 
A severe mathematical error was discovered in the `servo_desync` safety check. The formula was:
`delta = abs((actual - base_offset) - cmd_pwm)`
Since both `actual` (raw servo position) and `cmd_pwm` were absolute values (~500), subtracting the `base_offset` (~500) from `actual` resulted in a value near 0. Subtracting `cmd_pwm` (~500) then yielded an artificial `delta` of ~500. This massively exceeded the `PWM_DESYNC_THRESH` (120), causing an immediate, false-positive desync trigger every single time a valid servo readback was received.

**Fix:**
Corrected the formula to `delta = abs(actual - cmd_pwm)` in `pug_rl_node.py` to properly evaluate the physical tracking error.
