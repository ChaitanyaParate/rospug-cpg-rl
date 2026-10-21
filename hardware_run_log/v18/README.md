# Run v18
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.


## Observations
- Robot still moves **backward**.
- The `vel_x = cmd_vx` proxy fix successfully removed the constant maximum velocity error. Policy action deltas (`delta_thigh`, etc.) were much more stable and no longer saturated (e.g., maximum delta was ~0.7 raw, instead of 0.99 in v17).

## Analysis

### Issue 1: CPG Phase Observation Scrambling (Root Cause of Backward Motion)
- **Root Cause:** A critical sim-to-real mismatch in the observation space (`obs[45:53]`).
- **Details:**
  - **Hardware Implementation:** `pug_rl_node.py` was interleaving the phases `[sin_LF, cos_LF, sin_LB, cos_LB, ...]` and used the raw `y` and `x` state variables from the CPG.
  - **Simulation (Isaac Lab):** `rospug_env.py` places all 4 sines followed by all 4 cosines `[sin_LF, sin_LB, sin_RF, sin_RB, cos_LF, cos_LB, cos_RF, cos_RB]`. Furthermore, simulation normalizes these vectors onto the unit circle using `sin(atan2(y, x))` and `cos(atan2(y, x))`.
- **Effect:** The policy's last 8 inputs were completely scrambled. The policy had no accurate knowledge of the current gait phase, leading to erratic or backward motion as it output actions based on an entirely wrong perception of the leg states.
- **Fix Applied:** Modified `pug_rl_node.py` to calculate the CPG phase observations exactly as done in Isaac Lab: computed the angle with `atan2(phase_y, phase_x)`, and separated the sines and cosines into two blocks of 4.

### Note on Telemetry 
- The logged `delta_thigh` array in `action` displays the raw policy outputs `[-1.0, 1.0]` before `THIGH_DELTA_SCALE` (0.25) is applied, meaning the actual adjustments to the amplitude are much smaller than they appear in the log.

## Next Steps
- Deploy and test v19 with the corrected CPG phase observation ordering. This should finally align the policy's phase awareness with reality.
