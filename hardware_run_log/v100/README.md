# v100 Hardware Run Analysis (Calf Direction Inversion)
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.


## 1. What Happened in v100?
With the thigh symmetry fixed, the robot walked much straighter, but a critical new problem emerged: the calves were dragging on the ground or not lifting correctly during the swing phase. 

## 2. Root Cause 1: Inverted Calf Mappings
Analysis of the logs showed that the CPG was correctly commanding the calves to lift during the swing phase (`stance == False`). However, the physical hardware was doing the exact opposite—pushing the calves DOWN into the ground.

## 3. The Physical Hardware Truth
The mapping for the calves was inverted relative to the physical servo orientations. A comprehensive audit of all four calf mappings based on the physical ground truth (documented in the `README.md`) was required:
- **FL (ID6)**: PWM > 500 = Up. (Negative slope)
- **FR (ID3)**: PWM > 500 = Up. (Negative slope)
- **BL (ID12)**: PWM > 500 = Up. (Positive slope)
- **BR (ID9)**: PWM < 500 = Up. (Positive slope)

## 4. The Final Mapping & Fix Applied
The CPG logic itself was correct, but the conversion from the CPG action space (`ctrl`) to PWM needed to account for the specific slopes and orientations of each physical servo.

**The Fix:**
I audited and corrected the signs for all calf calculations in the `_action_to_pwm` function inside `pug_rl_node.py` to ensure that a positive "lift" command from the CPG translated to the correct upward PWM shift for every individual leg.
