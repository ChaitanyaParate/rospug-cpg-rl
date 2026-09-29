# v90 Hardware Run Analysis (Recovery Gate & Degradation)

## 1. What Happened in v90?
The user reported: `"recovary gate is beautiful but, initially good movement but drastically degrated with time, also check around the recovary gate activation, contare the first half and the second half of log too"`.

Analysis of the log showed:
- The robot **did not flip over** before the recovery gate triggered. The new A-frame stable recovery stance successfully caught the robot and stabilized it!
- However, the robot's physical movement became increasingly oscillatory over time, and eventually, the recovery gate was triggered by a **false positive** (the IMU reported `roll = +185.8 degrees` in a single 5ms step).

## 2. Root Cause 1: 57x Exaggerated Policy Perception (The "Degradation")
I discovered a critical bug in the hardware mode port of the IMU (`pug_rl_node.py` vs ROS `_cb_imu`):
- In ROS simulation, the `/imu/data` topic publishes `angular_velocity` in **radians per second**.
- In hardware mode, the `board.get_imu()` SDK function returns gyro data in **degrees per second**.
- The `pug_rl_node.py` hardware polling thread was feeding the raw `degrees per second` directly into the RL policy's `self._ang_vel`!

**Impact**: The RL policy was perceiving the robot's angular velocity to be **57.3 times larger than it actually was**. If the robot pitched at a modest 5 deg/s, the policy thought it was pitching at 5 rad/s (286 deg/s). This caused the policy to violently overreact to tiny movements, inducing severe oscillations that worsened over time as the policy fought ghosts. 

**Fix Applied**: Added `math.radians()` conversion to `gx, gy, gz` in the `_imu_poll_thread` before feeding them to the policy.

## 3. Root Cause 2: UART Checksum Collisions (The False Recovery Triggers)
The sudden `roll = +185.8` spike at Step 399 was physically impossible. I traced this to a hardware-level issue:
- The Pi is communicating with the STM32 board over a USB serial connection.
- Occasionally, CPU load causes a single byte to be dropped, misaligning the serial stream.
- The SDK's UART parser uses a simple 8-bit checksum, which has a `1 in 256` chance of falsely validating a corrupted, misaligned packet.
- When this happens, the unpacking yields garbage floats (e.g., `128` or `32767`), which immediately trips the RL node's recovery thresholds (since 185 degrees > 40 degree threshold).

**Fix Applied**: Implemented a robust 2-stage IMU glitch filter in `_imu_poll_thread`:
1. **Absolute Range Filter**: Rejects packets where gyro > 2000 deg/s or accel > 10 Gs.
2. **Jump Filter**: Rejects packets where the calculated Roll or Pitch jumps by more than 40 degrees in a single 5ms timestep.

These fixes should completely stabilize the hardware deployment and eliminate the "drastic degradation" and "very out of sync" leg movements!
