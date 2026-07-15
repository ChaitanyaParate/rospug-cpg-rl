# ROSpug Hardware Latency Debugging (July 2026)

This document summarizes the exhaustive hardware benchmarking session conducted to characterize the ROSpug's servo latency and determine the viability of a 100Hz Reinforcement Learning (PPO) deployment.

## 1. The Rad-to-Unit Scaling Bug
**Finding:** The original Hiwonder `pug_node.py` firmware and all our early benchmarks were using an incorrect scaling factor to convert radians to servo units. They assumed that 1000 servo units mapped to 180° ($\pi$ radians). 
**Truth:** The Hiwonder HTS-30HS datasheet explicitly states that the 0-1000 range corresponds to **240°** (4.18879 rad).
**Impact:** Every kinematics command was physically moving the servos 33% further than intended, worsening torque loads and artificially increasing transit times.
**Resolution:** The conversion factor was corrected globally (`4.18879 / 1000.0`).

## 2. The Blocking Polling Trap
**Finding:** Our initial step-response benchmarks showed a catastrophic ~212ms tracking latency. This led to a false hypothesis that the RL policy needed to be downsampled to 50Hz.
**Truth:** The 212ms latency was a measurement artifact. Mixing blocking ROS service calls (`get_bus_servo_state` with a 0.1s timeout) on a half-duplex UART bus inside the write-loop artificially throttled the control rate to ~35-40Hz.
**Resolution:** We built a dedicated `bench_hardware_limits.py` diagnostic suite to test writing independently of reading.

## 3. 100Hz Viability & Bus Bandwidth
**Finding:** The system can flawlessly sustain 100Hz streaming control.
* **Test 1 (Single Servo Write):** Mean ROS IPC publish time was `0.327 ms` (Max: 6.74 ms). The Jetson sustained a perfect 100.0Hz loop for 60 seconds with zero drift.
* **Test 2 (Full 12-Servo Batch):** Mean publish time was `0.984 ms` (Max: 16.16 ms). The STM32 parses the full-body payload without backlogging the PySerial buffer. 
* **Serial Math:** At 115200 baud (11.5 KB/s), a 100Hz stream of 12-servo packets consumes roughly 4 KB/s. The physical shared-bus topology is NOT a bottleneck.

## 4. Command Preemption (Streaming Support)
**Finding:** The HTS-30HS servo firmware natively supports command preemption.
**Test:** We commanded the servo to move to position 800 with a 500ms duration, and 50ms later commanded it to position 200.
**Result:** The servo reached position 507 and immediately reversed course. It does not rigidly lock into queued trajectories, proving that 100Hz streaming delta-commands will be executed instantly.

## 5. True Tracking Latency
With polling artifacts removed and proper streaming applied, the **true physical tracking latency** (the time it takes the motor to overcome inertia and physically swing the leg) is:
* **Unloaded Thigh:** `56.1 ms`
* **Loaded Thigh:** `76.1 ms`

**Conclusion:** At 100Hz (`CTRL_HZ=100`), a 76ms delay is roughly 7 to 8 policy steps. This is completely manageable using standard PPO Domain Randomization. The `pug_env.py` has been updated to `DR_LATENCY_RANGE = (50, 90)`. We do not need to drop to 50Hz.

*(Note: The exact phase shift latency will be verified tomorrow using uniform resampling (`np.interp`) to correct for irregular polling jitter).*

## 6. The `get_voltage` Driver Bug
**Finding:** During Test 4, attempting to poll per-servo voltage (`cmd.get_voltage = 1`) caused the `get_state` service call to silently crash, returning 0 samples. 
**Truth:** The original Hiwonder ROS driver (`ros_robot_controller_node.py`) contains a fatal typo. It attempts to call `self.board.bus_servo_read_voltage()`, but the SDK method is actually named `bus_servo_read_vin()`. This raises an unhandled `AttributeError` that kills the service connection.
**Resolution:** Rather than modifying the production driver source code, we bypassed the broken per-servo voltage read and instead subscribed to the global `/ros_robot_controller/battery` topic to monitor bus voltage sag.

## 7. Next Steps (Pending Battery Charge)
While the thigh tracks perfectly under load (96.4% amplitude preservation), the overloaded Calf joint showed 85.2% amplitude preservation (a ~15% loss in stroke). 
**Pending Test:** Run Test 4 (`bench_hardware_limits.py --test 4`) on the loaded calf to measure the global battery voltage. We must determine if this amplitude loss is a mechanical PID torque limit or simply a result of the battery sagging when 12 loaded servos draw stall current.
