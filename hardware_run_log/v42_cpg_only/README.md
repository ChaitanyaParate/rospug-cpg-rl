### v42_cpg_only
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.


**Focus:** Testing the desync fix from v41.

**Observations:**
The robot trotted successfully without the desync loop, but immediately entered recovery mode upon hitting ~45-50 rad/s gyro noise from normal walking. The Python node then crashed with a `Traceback (NameError)`, causing the servos to completely lose torque and the robot to collapse.

**Root Cause 1 (False Positive Gyro Limit):**
A typo in `pug_rl_hw.launch` (`recover_gyro_thresh`) was corrected to `recovery_gyro_thresh`. However, the value in the launch file was set to `40.0`. Previously, the typo caused the node to fall back to a hardcoded default of `200.0`. By fixing the typo, we inadvertently enforced a `40.0 rad/s` limit. Since normal hardware trot vibrations peak around `45.0 - 50.0 rad/s`, the robot constantly falsely detected a tumble.

**Root Cause 2 (Node Crash / Torque Loss):**
During the v41 bugfix in `_recovery_gate`, the `base_offset` variable declaration was accidentally deleted. When the false-positive gyro limit triggered the recovery gate, the node attempted to print a warning log containing `base_offset`. This threw a `NameError`, crashing the ROS node and severing the serial command stream to the hardware, resulting in a sudden loss of servo torque.

**Fix:**
1. Re-added `base_offset = self._encoder_offsets.get(sid, 0)` in `_recovery_gate`.
2. Increased `recovery_gyro_thresh` to `200.0` in both `pug_rl_hw.launch` and the node defaults to correctly bypass normal mechanical chatter.
