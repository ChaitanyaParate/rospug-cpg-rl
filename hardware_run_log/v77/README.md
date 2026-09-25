# v77 Run Log

**Date:** March 2, 2023
**Status:** Failed (Erratic movement)

## Summary
Follow-up to `v76` with added debugging. The user reported: *"movement is very very very bad"*.

## Root Cause Analysis
The observation poisoning bug (injecting structural offsets into the policy's action history) was still active. Furthermore, analysis revealed a mismatch in `_joint_names` indexing, which was corrupting the mapping of internal state arrays (such as the target joint limits) and producing mismatched log telemetry.
