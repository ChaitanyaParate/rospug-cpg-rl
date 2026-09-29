# V88 Run Analysis & Fix

## The Issue in V88
In v88, the robot spun violently out of control (yaw rate hit the 128 rad/s gyro max) and the legs were visibly out of sync.

## The Root Cause: A Parenthesis Error
When I reverted the kinematic mapping back to the "Safe Save Point" (`ffb5a8b`), I accidentally copied the old parenthesis grouping for the thigh formula:
```python
# The v88 formula
ctrl[j_thigh] = ts * (curr_thigh_amp * theta[cpg_thigh] + thigh_offset[i])
```

Because `ts = -1` for the left legs (FL and BL), and the RL policy outputs a negative `thigh_offset` for the left legs to lean them forward, the `ts` multiplier **inverted the negative offset into a positive one**. 

This caused the static offset and the dynamic CPG swing to fight each other directly:
* Left Swing (`ts*theta`) tries to push the PWM **down** (to swing forward).
* Left Offset (`ts*offset`) tries to push the PWM **up** (to lean backward).
* Result: The left legs barely moved while the right legs took huge steps, instantly spinning the robot.

## The Fix
I have moved `thigh_offset[i]` **outside** the `ts` multiplier:
```python
# The fixed formula
ctrl[j_thigh] = ts * (curr_thigh_amp * theta[cpg_thigh]) + thigh_offset[i]
```
Now, the RL policy's offset is applied natively to the joint space without being inadvertently flipped by the hardware's `ts` CPG modifier.

This matches the exact math needed to preserve the left-right axis symmetry in the safe save point. You are good to run the robot again!
