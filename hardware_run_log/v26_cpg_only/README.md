# Hardware Run: v26_cpg_only
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.


## Observation
The robot triggered the recovery gate immediately at Step 1 and essentially flipped over, reaching a massive 174.1° roll and 74.3° pitch. Out of 474 total steps, 365 steps were spent in recovery mode.

## Root Cause
This run is part of the "Explosive Startup" sequence (v23-v27). The `HW_THIGH_SCALE` was set to a massive `2.8` multiplier. This caused the CPG thigh commands to explode to ~45° sweeps the very instant the RL loop began, generating a violent physical torque that flipped the robot upside down within milliseconds of startup.

## Fix
Identified and fixed in v27/v28 by reducing `HW_THIGH_SCALE` to `0.90` and implementing a 1.0s IMU settle time before activating the RL control loop.
