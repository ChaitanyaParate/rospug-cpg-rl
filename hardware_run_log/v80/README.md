# v80 Run Log
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.


**Date:** March 2, 2023
**Status:** Failed (Aggressive spinning)

## Summary
The user reported: *"robot is aggressively going in circles and same servos are moving/rotating too much"*.

## Root Cause Analysis
In the previous fix, only the Back Right thigh was inverted to match Isaac Lab. Detailed analysis of `v80` revealed that **all four thigh servos** were actually inverted in the hardware mapping relative to Isaac Lab (where `theta` sweeps backward in stance). 

Because only one leg was fixed, three legs swept forward during stance (pushing the robot backward) and one leg swept backward (pushing the robot forward). This created massive asymmetrical torque, violently spinning the robot (17 rad/s yaw) and causing the calves to flail wildly as the policy panicked.

**Resolution:** The hardware mapping in `pug_rl_node.py` was updated to invert the control sign (`-(ctrl)`) for all four thighs to perfectly align with the Isaac Lab convention.
