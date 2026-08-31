# Run v30

## Observations
- Robot experienced explosive, violent movement on startup and immediately fell over.

## Analysis
- `_cpg_to_joints()` read an uncalibrated raw IMU roll value (-31.14°) on boot.
- This resulted in an immediate, violent `hip_base` command of ~25° of lateral splay, which destabilized the stance and tipped the robot forward.

## Fixes Implemented
- Ensured that `_imu_roll_bias` and `_imu_pitch_bias` are subtracted from the raw IMU data *before* the CPG-to-Joint mapping function is called.
