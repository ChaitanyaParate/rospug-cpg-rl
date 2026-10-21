# v79 Run Log
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.


**Date:** March 2, 2023
**Status:** Failed (Legs sweeping backward)

## Summary
The user reported: *"legs are going too backwards especially back right leg"*.

## Root Cause Analysis
Analysis of the `thigh_offset` outputs revealed a URDF mirroring flaw in the Isaac Lab simulation. The policy learned to output a negative command to move the Back Right leg forward. However, the physical hardware mapping used `+(ctrl)` for the thighs. Because the hardware mapped a negative command to backward motion, the back right leg physically moved backward instead of forward. A fix was applied to invert `BR_thigh` to match Isaac Lab.
