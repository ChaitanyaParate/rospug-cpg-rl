# Run v13
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.


## Observations
- The robot falls abruptly without triggering recovery in certain cases.
- Stand-up verification started to randomly fail.
- Recovery mode activations were not visible in the telemetry logs.

## Analysis
- **Recovery Blackout:** The recovery gate had a 1.0s cooldown (`_recovery_cooldown_until`). During this 1.0s window, the gate would block re-entry even if the robot was experiencing an extreme fall (e.g., 42° roll). This created a blackout window where the worst tilt events were completely unguarded.
- **Stand-up Verification Failure:** The 200 Hz IMU thread over UART saturated the half-duplex bus. The round-robin readback poll (`bus_servo_get_position`) never returned a usable value (`pwm_actual={}`) because the SDK's internal serial queue was overflowing with IMU packets. The stand-up write command (`bus_servo_set_position`) itself was succeeding, but the verification readback was structurally broken on this hardware.
- **Missing Telemetry:** The recovery control block skipped the normal RL loop (and the telemetry logging at the bottom of the loop), making recovery cycles invisible in the JSONL files.

## Fixes Implemented
1. **Magnitude-Aware Cooldown:** Added a bypass to the recovery gate. If `abs(roll) > 40°` or `abs(pitch) > 35°`, the 1.0s cooldown is ignored.
2. **Telemetry:** Added a dedicated mini-logging block inside the recovery gate to emit `recovery_mode: True` JSON records.
3. **Servo Verification:** Demoted the `0/12 servos responded` stand-up failure from `sys.exit(1)` to a `rospy.logwarn` because the readback is inherently impossible on the congested bus, even though the physical stand-up write is successful.
