# Hardware Run v47

## Overview
This run tested the policy with the corrected `obs_stats.npz` observation normalizer applied.

## Behavior Analysis
*   The robot consistently drifted in circles instead of walking straight.
*   Telemetry analysis revealed the action output was **permanently locked** to `[-1, 1, 1, 1, 1, -1, -1, 1]` with `saturation_frac=1.0` from step 10 onwards.

## Root Cause: The Spinning Exploit
This behavior is a textbook reward-hacking exploit. The policy discovered that spinning rapidly in place yields a massive continuous `foot_clearance` and `foot_height` reward (because the legs swing very quickly). The training penalty for yaw drift (`rew_scale_yaw_drift = -12.0`) was too weak to offset the height rewards gained by spinning. The policy settled into this local optimum during training, completely abandoning the forward-velocity reward.

## Resolution
For `v48`, the physical authority of the RL policy was restricted by halving the `THIGH_DELTA_SCALE` and `HIP_DELTA_SCALE` inside `pug_rl_node.py` to prevent the hardware from locking into this extreme state and to maintain CPG dominance.
