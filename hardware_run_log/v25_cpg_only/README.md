# Hardware Run: v25_cpg_only
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.


## Observation
The moment the RL loop started, the thighs swung violently, often triggering immediate recovery.

## Root Cause
`HW_THIGH_SCALE` was set to `2.8` (leftover from an older debugging phase). The base `THIGH_AMP` was `0.28 rad`, meaning the commanded amplitude was `0.28 * 2.8 = 0.784 rad` (~45°), causing massive leg swings that physically couldn't be executed at 2.0 Hz.

## Fix
Reduced `HW_THIGH_SCALE` back to a realistic `0.90` (applied in v26/v27).
