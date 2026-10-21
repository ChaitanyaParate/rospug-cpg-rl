# Hardware Run v58
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.


## Summary
- **Log File**: `pug_rl_20230302_210145.jsonl`
- **Result**: Robot initially moves well, but movement quickly degrades and explodes, leading to persistent circular motion (circling).

## Observations
- The robot's movement starts off symmetric and stable.
- After a short period, the movement degrades rapidly ("explodes") and the robot begins moving in a continuous circle.

## Root Cause Analysis
- **CPG Symmetry Check**: Analysis of the telemetry data confirmed that the base CPG (Central Pattern Generator) output remains perfectly symmetric. The Left-Front (LF) and Right-Back (RB) oscillators output identical amplitudes.
- **Policy-Driven Asymmetry**: Since the underlying CPG is symmetric, the RL policy (acting as a residual controller) is the active agent driving the asymmetric movement.
- **Action Space Limitations**: The policy struggles to maintain stable, symmetric movement using the 8-dim residual control scheme, where it outputs deltas that are added to hardcoded `AMP` constants. The hardcoded calf multipliers and clipping logic further complicated the sim-to-real gap, making it difficult for the policy to recover once the movement starts to degrade.

## Next Steps
- The residual 8-dim action space is insufficient for stable locomotion.
- A structural change to the action space is required, moving to a **16-dim PMTG (Policy Modulates Trajectory Generator)** architecture (implemented in v60) where the policy directly controls the absolute amplitudes of all joints, natively enforcing symmetry.
