# v43_cpg_only
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.


**Date:** March 2, 2023
**Configuration:** `open_loop:=true`, CPG only.

### Logs
* `pug_rl_20230302_210149.jsonl` (First run)
* `pug_rl_20230302_210835.jsonl` (Second run after Ctrl+C)

### Key Observations & Discoveries
1. **Rear Knees Touching Ground:** During these runs, it was visually confirmed that the back legs were dragging and the rear knees were actively hitting the ground during the stance phase.
2. **Root Cause Identified:** The rear calf amplitude (`c_amp`) was scaled up significantly (to 1.65 rad) to provide adequate ground clearance during the swing phase. However, the original CPG formula coupled the swing amplitude directly to the stance depth. As a result, the higher amplitude drove the rear legs too deep into a bent position during the stance phase, forcing the knees into the floor.

### Fix Implemented
* **Stance Depth Decoupling:** Following this run, the hardware `pug_rl_node.py` logic was updated to decouple the swing amplitude from the stance depth limit. The rear stance depth is now capped at `CALF_AMP` (the front-leg equivalent), preventing the knees from striking the ground while preserving the high-clearance swing.
* This exact same kinematic fix was also mirrored into the Isaac Lab simulation environment (`rospug_env.py`) prior to the new Stage 0 training.
