# Hardware Run v46
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.


## Overview
This run represents the initial deployment of the Stage 2 Domain Randomization policy (`model_7000.pt` from Run 35) to the physical Jetson Nano.

## Issues Identified
1. **Dimension Mismatch Crash:** The node initially crashed because it expected a 53D observation space and 9D action space (from older policies), but the new Trot-only policy uses a 52D observation space and 8D action space. The `pug_rl_node.py` buffers were refactored to match the 8-dim action output.
2. **Missing Normalization:** The `obs_stats.npz` file containing the running mean and variance from the training environment was missing. Because the policy was fed un-normalized raw observations, it operated entirely out-of-distribution (OOD).
3. **Behavior:** The un-normalized observations caused the policy to instantly saturate, outputting chaotic, maximum-magnitude actions (±1.0).

## Resolution
The `obs_stats.npz` was extracted from the training checkpoint and patched (degenerate static dimensions set to `mean=0, std=1`) for deployment in `v47`.
