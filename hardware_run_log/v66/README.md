# Run v66
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.


**Date:** 2023-03-02
**Log File:** `pug_rl_20230302_210512.jsonl`

### Observation
- The robot is marching at the same spot (zero forward progress).
- It is simultaneously rotating in place.

### Analysis
- Forward velocity command (`vx`) is not manifesting as forward translation.
- The asymmetrical thrust (causing the rotation) is overpowering the forward propulsion.
- Policy seems to be exploiting the CPG phase to maintain upright posture but failing to produce coordinated forward locomotion, resulting in a marching/rotating behavior.
