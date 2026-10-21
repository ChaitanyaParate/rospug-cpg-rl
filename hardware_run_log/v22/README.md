# Run v22 (Telemetry Readback & DESYNC Detection)
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.


## Observations
- The hardware telemetry `pwm_actual` field was completely empty (`{}`) in all previous runs.
- The `bus_servo_get_position` readback was previously thought to be a hardware limitation of the half-duplex UART bus failing under the 200 Hz IMU thread congestion.

## Analysis: The Python TypeError Bug
1. **SDK Method Bug:** A standalone diagnostic script revealed the hardware functions perfectly with a 0.0ms turnaround delay. The code was calling `bus_servo_get_position` which does not exist in the SDK, instead of the correct `bus_servo_read_position`.
2. **TypeError Swallowing:** The correct SDK method returns a Python List (e.g., `[501]`). The `pug_rl_node.py` script attempted to cast this to an integer via `int([501])`, throwing a `TypeError`.
3. **The Silent Failure:** A silent `except Exception: pass` swallowed both the `AttributeError` and the `TypeError`, completely hiding the bug and falsely placing the blame on the UART hardware.

## Fixes Implemented
- Corrected the SDK method call to `bus_servo_read_position` in both the initial status check and the step-by-step round-robin loop.
- Fixed the Python type cast to use the first element of the returned list: `int(actual[0])`.
- Removed silent `except` blocks and added explicit `rospy.logwarn` messages for readback failures.
- **Result:** Hardware telemetry is now perfectly populated. The readback loop successfully detects physical servo stalls (DESYNC) and instantly triggers the Recovery Gate to protect the servos from burnout (demonstrated when a stalled `BL_hip` was detected after a fall, and a snagged `BR_thigh` tripped the recovery gate).
