# v103 Hardware Run Analysis (Backward Walk & Offset Dominance)
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.


## 1. What Happened in v103?
After the FR calf inversion fix, the user reported a bizarre new behavior: `"now robot is going backwards and going in circle in the left direction"`.

## 2. Root Cause 1: Thigh Offset Dominating Amplitude
A complete mathematical trace of the CPG states in the v103 logs revealed that the CPG sequence was perfectly correct (`calf UP -> thigh FORWARD -> calf DOWN -> thigh BACKWARD`). The issue was in the *magnitude* of the policy's outputs.

The RL policy was saturating the `thigh_offset` to **±0.15 rad**, which was equal to or greater than the `thigh_amp` (**~0.15 rad**). 

**Impact**: When `|offset| >= amp`, the center of the leg's oscillation shifts so far that the oscillation no longer crosses the neutral axis. During the stance phase (when the foot is on the ground), instead of sweeping backward to push the body forward, the leg swept FORWARD, physically pushing the robot's body backward. 

Because the Left Front (LF) offset was more extreme than the Right Front (RF) offset, the robot was also pushed unevenly, causing a left yaw.

## 3. The Physical Hardware Truth
The robot's forward propulsion relies on the stance leg having a net backward stroke relative to the body. If the offset is allowed to overwhelm the amplitude, this physical requirement is violated, and the robot walks backward.

## 4. The Final Mapping & Fix Applied
The `thigh_offset` must be dynamically constrained so it never overwhelms the `thigh_amp`.

**The Fix:**
I added a dynamic, amplitude-relative clip in `pug_rl_node.py` immediately after the diagonal symmetry calculation:
```python
# Clip offset to ±50% of per-leg amplitude
for i in range(4):
    max_off = 0.5 * thigh_amp_new[i]
    thigh_offset_new[i] = np.clip(thigh_offset_new[i], -max_off, max_off)
```
This guarantees that every leg will always have a net backward stroke during its stance phase, guaranteeing forward propulsion regardless of what the policy attempts to do.
