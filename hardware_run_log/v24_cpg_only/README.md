# Hardware Run: v24_cpg_only
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.


## Observation
The robot triggered the recovery gate immediately at Step 1 and reached extreme angles (over 100° roll, 83° pitch), spending the vast majority of the 19-second run in recovery mode.

## Root Cause
This run was part of the "Explosive Startup" sequence (similar to v25-v27) caused by the `HW_THIGH_SCALE = 2.8` multiplier leftover from an older debugging phase. It commanded massive `0.784 rad` (~45°) thigh swings the moment the RL loop engaged, destabilising the robot instantly.

## Fix
Identified and fixed in v27/v28 by reducing `HW_THIGH_SCALE` back to `0.90` and implementing a 1.0s IMU settle time.
