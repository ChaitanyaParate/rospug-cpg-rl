# v78 Run Log

**Date:** March 2, 2023
**Status:** Failed (Erratic movement)

## Summary
The user reported: *"very bad leg movement and position"*.

## Root Cause Analysis
The observation poisoning bug was resolved before this run, and the hardcoded `default_joint_pos` structural leans were removed (since the 16-dim architecture natively handles structural leans via `thigh_offset`). However, the robot still failed to walk because of an underlying hardware mapping inversion that had been masked by the previous bugs.
