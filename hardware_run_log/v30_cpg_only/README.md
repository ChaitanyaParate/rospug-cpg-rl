# Run v30
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.


## Observations
- Robot experienced explosive, violent movement on startup and immediately fell over.

## Analysis
- `_cpg_to_joints()` read an uncalibrated raw IMU roll value (-31.14°) on boot.
- This resulted in an immediate, violent `hip_base` command of ~25° of lateral splay, which destabilized the stance and tipped the robot forward.

## Fixes Implemented
- Ensured that `_imu_roll_bias` and `_imu_pitch_bias` are subtracted from the raw IMU data *before* the CPG-to-Joint mapping function is called.
