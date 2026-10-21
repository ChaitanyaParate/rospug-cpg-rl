# Hardware Run v48
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.


## Overview
This run tested the hardware mitigation for the spinning exploit. In `pug_rl_node.py`, the action authority was halved (`THIGH_DELTA_SCALE` from 0.25 to 0.125, `HIP_DELTA_SCALE` from 0.35 to 0.175) to restrict the physical range of the exploit and keep the CPG as the dominant signal.

## Telemetry Analysis
*   **Action Saturation:** Still extremely high. >53% of actions were >0.5, and 26% were pegged at exactly 1.0. The policy is still intentionally commanding the spinning exploit `(1.0, -1.0, -1.0, 1.0)`.
*   **Physical Effect:** The mitigation worked partially. The mean gyro dropped to `41.5 rad/s` (from over 100+ rad/s previously) because the robot's physical turning capability was clamped. However, a fall occurred roughly every 130-150 steps (5-6 seconds) because the maximum-magnitude diagonal hip-shifts destabilize the forward CPG thrust.
*   **Control Loop Latency:** The median actual step interval was recorded at `0.040s` (25 Hz achieved), falling 17% short of the 30 Hz target. This is caused by synchronous JSON logging and 1ms serial readbacks blocking the control loop on the Jetson Nano.
*   **Observation Generation:** Confirmed that `_joint_pos` and `_joint_vel` in the observation vector are strictly populated via a synthetic Low-Pass Filter (LPF) of the commands, not raw hardware readbacks (since `pug_node` is disabled during RL control).

## Resolution
Because the policy is structurally stuck in a local optimum, physical clamping is insufficient. The `rew_scale_yaw_drift` penalty in simulation was drastically increased from `-12.0` to `-30.0`, and a fresh training run (Run 36, `DR_STAGE=0`) was initiated to train a policy free of this exploit.
