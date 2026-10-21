# v97 Hardware Run Analysis (The Strong CW Yaw)
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.


## 1. What Happened in v97?
After fixing the basic forward/backward mappings, the robot demonstrated a strong tendency to turn sharply to the right (a clockwise yaw) during locomotion, rather than walking in a straight line. 

## 2. Root Cause 1: Asymmetric Learned Offsets
Analysis of the `thigh_offset` outputs from the RL policy revealed a massive imbalance between the left and right sides of the robot. 
- The Right Front (RF) leg received an offset of **+0.076 rad**.
- The Left Front (LF), Left Back (LB), and Right Back (RB) legs received offsets of roughly **-0.67 rad**.

**Impact**: This massive difference translated to a **42 PWM L/R imbalance**. The left side of the robot was sweeping its legs much further backward than the right side. In simulation, the policy might use this to counteract simulated forces, but on real hardware with physical friction, it acts like a differential drive tank, driving the robot into a tight right turn.

## 3. The Physical Hardware Truth
The raw policy outputs for `thigh_offset` cannot be trusted directly on hardware. Real-world friction and mass distribution mean the robot cannot self-correct these offsets like it can in a physics engine.

## 4. The Final Mapping & Fix Applied
To achieve straight-line walking, the Trot gait must enforce diagonal symmetry. The diagonal pairs (LF+RB and LB+RF) must share the same `thigh_offset` and `thigh_amp` to maintain a straight trajectory.

**The Fix:**
I implemented diagonal symmetry averaging for the `thigh_offset` in `pug_rl_node.py` just before applying the values to the CPG:
```python
avg_01 = (thigh_offset_new[0] + thigh_offset_new[3]) / 2.0  # LF+RB
avg_12 = (thigh_offset_new[1] + thigh_offset_new[2]) / 2.0  # LB+RF
thigh_offset_new[0] = thigh_offset_new[3] = avg_01
thigh_offset_new[1] = thigh_offset_new[2] = avg_12
```
This completely removed the cross-diagonal asymmetry, eliminating the CW yaw.
