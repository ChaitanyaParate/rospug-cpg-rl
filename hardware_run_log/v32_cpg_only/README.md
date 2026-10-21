# Run v32
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.


## Observations
- Robot tripped itself and fell (Roll 23°, Pitch 24°).
- Triggered recovery mode falsely on Step 199.

## Analysis
- Servo bus vibration caused `gyro_mag` to spike to 97 rad/s, falsely tripping the 80.0 rad/s `recovery_gyro_thresh`.
- In recovery mode, the node interpolated from `_joint_pos` to neutral. Because `_joint_pos` updates 1 servo per step over serial, 11 of 12 joints were stale (up to 400ms old).
- Interpolating from past states wrenched the legs backwards in time, physically tripping the robot.

## Fixes Implemented
- Increased `_recover_gyro_thresh` from 80.0 to 200.0 rad/s to ignore servo chatter.
- Updated `_pre_recovery_joints` to capture `self._last_cmd_ctrl` instead of the stale physical readback.
