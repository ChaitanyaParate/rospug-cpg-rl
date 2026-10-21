# Hardware Run: v27_cpg_only
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.


## Observation
The robot triggered the recovery gate immediately at Step 0 and reached a 128.4° roll and 83.5° pitch. Out of 549 total steps, 398 steps were spent in recovery mode.

## Root Cause
This is the final run of the "Explosive Startup" sequence (v23-v27). The `HW_THIGH_SCALE` was set to a massive `2.8` multiplier. This caused the CPG thigh commands to explode to ~45° sweeps the very instant the RL loop began, generating a violent physical torque that destabilised the robot instantly.

## Fix
This was the run where the root cause was finally identified. The fix was applied immediately after this run (for v28) by reducing `HW_THIGH_SCALE` to a realistic `0.90` and implementing a 1.0s IMU settle time before activating the RL control loop to ensure accurate orientation readings.
