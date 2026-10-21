# v64 Hardware Run Log
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.


**Date:** 2023-03-02
**Log File:** `pug_rl_20230302_210443.jsonl`
**Policy/Settings:** Retrained policy with `-6.0` diagonal asymmetry penalty.

## Run Statistics
- **Duration:** 69.7s (1503 steps)
- **Saturation:** 52.2% mean
- **Circling:** Severe, jerky left circling (Gyro Z mean = +2.25 rad/s)
- **Yaw Bias:** Net hip action mean = +0.186

## Analysis
The new policy with the heavy `-6.0` penalty successfully forced symmetry in the thighs (LF and RB thigh amplitudes perfectly matched). However, the circling issue persisted, becoming more erratic and jerky.

A deep dive into the log data uncovered two critical issues:
1. **Calf Saturation:** The policy pegged both LF and RB calves at maximum extension (>0.685) for 78% of the run, leaving no control margin.
2. **Hardware PWM Offset (Root Cause of Bias):** The PWM delta values (`cmd` - `actual`) showed a persistent +12.4 PWM lag on **Servo 3 (FR_calf)** and +12.7 PWM lag on **Servo 9 (BR_calf)**. The entire right side was mechanically lagging behind commanded position.
3. **Hip Sign Inversion Issue:** The LF hip logit saturated at `-1.0`, but the output mapped to positive yaw bias, indicating an inversion mismatch somewhere in the `_action_to_pwm` pipeline.

## Outcome
To correct the physical calf lag, an explicit hardware-level fix was added to `pug_rl_node.py`, directly injecting a `+12.0` PWM offset into `pwm[FR_calf]` and `pwm[BR_calf]` after conversion.
