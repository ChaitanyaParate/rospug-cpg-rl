# v45_cpg_only
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.


**Configuration:** `open_loop:=true`, CPG only.

### Logs
* `trot.jsonl` (639 steps, 27.0s duration)
* `walk.jsonl` (781 steps, 33.0s duration)

### Key Observations
* **Duty Factor Sync:** This run validates the new `dynamic_duty_factor` alignment between hardware (`pug_rl_node.py`) and simulation (`rospug_env.py`).
* **Root Cause:** In previous versions, the trot duty factor was set to `0.40–0.50`, which mathematically commands a 10–20% flight phase. On physical hardware, the servos act as a severe low-pass filter and smooth this out into a rough walking trot. However, when imported into Isaac Lab, the strict physics simulation executed the 15% flight phase flawlessly, causing the 1.6kg robot to drop 7cm out of the air on every cycle, destabilising the RL policy instantly.
* **Fix Applied:** The duty factor in `pug_rl_node.py` was raised to `0.60–0.65` (trot) and `0.70–0.75` (walk) to ensure at least two feet are grounded at all times, matching the `visualize_gaits.py` and Isaac Lab environments. These logs confirm the physical robot still trots smoothly under the higher duty factor, ensuring a 1:1 kinematic match between sim and real.
