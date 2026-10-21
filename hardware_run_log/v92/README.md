# v92 Hardware Run Analysis (The Thigh Direction Fix)
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.


## 1. What Happened in v92?
The user observed that the robot was consistently walking backwards or tumbling, despite the RL policy working perfectly in simulation. The robot struggled to propel itself forward, indicating a fundamental flaw in how the policy's actions were being translated to the physical hardware servos for the thighs.

## 2. Root Cause 1: Incorrect Thigh Mathematical Mappings
A deep dive into the URDF and hardware logs revealed a severe mismatch between simulation axes and physical hardware axes. 

In the ROS simulation (URDF):
- The **Left Legs** (FL, BL) require a **negative rotation** to move forward.
- The **Right Legs** (FR, BR) require a **positive rotation** to move forward.

## 3. The Physical Hardware Truth
Extensive testing with the A-frame stance proved a universal rule for the physical servos:
**For ALL four thighs, DECREASING the PWM value moves the leg FORWARD.**
- Left thighs (ID5, ID11) center at **700 PWM**.
- Right thighs (ID2, ID8) center at **300 PWM**.

## 4. The Final Mapping & Fix Applied
To perfectly reproduce the simulation on the hardware, the URDF rotations had to be mapped to the hardware's "decreasing PWM = forward" rule. 

**The Fix:**
I updated `pug_rl_node.py` with the mathematically proven mapping:
* **Left legs (FL, BL):** `pwm = 700 + ctrl` (where positive `ctrl` moves backward, decreasing PWM for forward motion).
* **Right legs (FR, BR):** `pwm = 300 - ctrl` (where negative `ctrl` moves forward, decreasing PWM for forward motion).

Additionally, I hardcoded the `FRONT_THIGH_OFFSET` to `0.15` in `pug_rl_node.py` to ensure the robot initiates its sequence with a perfect, stable A-frame pre-position.
