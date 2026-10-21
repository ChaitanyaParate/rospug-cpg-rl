# v62 Hardware Run Log
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.


**Date:** 2023-03-02
**Log File:** `pug_rl_20230302_210344.jsonl`

## Run Statistics
- **Duration:** 42.5s (898 steps)
- **Saturation:** 36.5% mean
- **Circling:** Severe (Gyro Z mean = +3.47 rad/s)
- **Yaw Bias:** Net hip action mean = +0.357

## Analysis
The robot walked reasonably well but exhibited a strong tendency to circle left (positive yaw bias). The diagonal asymmetry between pairs (LF/RB vs LB/RF) was relatively small (0.043 vs 0.042), but the net hip action was heavily biased positively, driving a continuous left turn.

## Outcome
This led to the investigation of diagonal asymmetry and the subsequent tweaking of the `diag_asym` penalty in later runs (v63, v64).
