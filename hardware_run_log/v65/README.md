# Run v65
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.


**Date:** 2023-03-02
**Log File:** `pug_rl_20230302_210253.jsonl`

### Observation
- The circling problem is still present.
- An attempted `+12` PWM offset compensation did not make a noticeable difference in stopping the spin.

### Analysis & Next Steps
- A deep dive into the PWM of each individual servo is required to understand the asymmetry causing the persistent rotation.
- Need to map out the exact behavior of `FR_hip`, `FL_hip`, `BR_hip`, and `BL_hip` alongside their thigh and calf counterparts.
