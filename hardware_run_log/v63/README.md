# v63 Hardware Run Log
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.


**Date:** 2023-03-02
**Log File:** `pug_rl_20230302_210235.jsonl`
**Policy/Settings:** `diag_asym` penalty applied

## Run Statistics
- **Duration:** 55.7s (1179 steps)
- **Saturation:** 48.0% mean
- **Circling:** Severe (Gyro Z mean = +3.15 rad/s)
- **Yaw Bias:** Net hip action mean = +0.315

## Analysis
The robot walked longer than v62 but still suffered from a severe left-circling problem. Deep-dive analysis of the actions revealed the root cause: the policy was "limping" due to a severe **diagonal imbalance**. 

- **Diag A (LF & RB)** was over-actuating (saturated calf limits, high thigh/hip actions).
- **Diag B (LB & RF)** was under-actuating (dragging).

This caused the policy to step much harder with the Front-Left and Back-Right legs, while dragging the other two, leading to the circling drift.

## Outcome
To suppress this limping behavior, the `rew_scale_action_diag_asym` penalty was heavily increased (to `-6.0`) in the training environment, and the policy was fine-tuned for deployment in v64.
