# v76 Run Log
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.


**Date:** March 2, 2023
**Status:** Failed (Erratic movement)

## Summary
This was the initial test of the new 16-dimensional PMTG architecture. The user reported: *"movement is very very very bad, legs are going too backwards"*.

## Root Cause Analysis
The primary issue in this run was "observation poisoning". The `last_cmd_ctrl` buffer (which feeds the policy its previous actions) was being incorrectly populated *after* the hardcoded `default_joint_pos` (structural leans) were added. The policy saw wild, non-zero past actions that it never actually output, causing it to "panic" and produce extreme compensatory commands.
