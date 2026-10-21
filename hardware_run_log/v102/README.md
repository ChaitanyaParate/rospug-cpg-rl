# v102 Hardware Run Analysis (FR Calf Jammed & Inverted)
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.


## 1. What Happened in v102?
The user reported: `"robot going in circle in the right direction, (check all servos, especially FR leg)"`.

## 2. Root Cause 1: FR Calf Mechanical Inversion
A detailed trace of the logs for the `FR_calf` (ID3) showed it was being commanded UP by the CPG, but the physical log confirmed the servo was moving DOWN. 

**Impact**: The FR leg was dragging on the ground during its swing phase, acting as an anchor and pulling the robot into a right-hand circle.

## 3. The Physical Hardware Truth
The physical `FR_calf` servo is mechanically mounted or wired inversely compared to the other calves. 
Furthermore, it has severe mechanical travel limits (jamming between ~474–561 PWM), significantly restricting its ability to lift. A `+12 PWM` offset that had been previously added as a patch was actually pushing it further into the jammed direction, exacerbating the problem.

## 4. The Final Mapping & Fix Applied
The `FR_calf` (ID3) required a custom `-ctrl` mapping to account for its physical inversion.

**The Fix:**
I inverted the `FR_calf` formula sign (`ctrl[10]`) in `pug_rl_node.py` and completely removed the harmful `+12 PWM` offsets from both `FR_calf` and `BR_calf` to prevent them from hitting their mechanical travel limits.
