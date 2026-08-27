# Hardware Run: v23_cpg_only

## Observation
The robot triggered the recovery gate immediately at Step 2 and essentially flipped over, reaching a catastrophic 168.4° roll and 62.6° pitch. Out of 695 total steps, 525 steps were spent in recovery mode.

## Root Cause
This run marks the beginning of the "Explosive Startup" sequence (v23-v27). The `HW_THIGH_SCALE` was set to a massive `2.8` multiplier. This caused the CPG thigh commands to explode to ~45° sweeps the very instant the RL loop began, generating a violent physical torque that flipped the robot upside down within milliseconds of startup.

## Fix
Identified and fixed in v27/v28 by reducing `HW_THIGH_SCALE` to `0.90` and implementing a 1.0s IMU settle time before activating the RL control loop.
