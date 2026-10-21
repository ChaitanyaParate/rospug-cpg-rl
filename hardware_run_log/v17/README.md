# Run v17
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.


## Observations
- Better and smoother movement confirmed (FL_thi span improved from 84 → 124 PWM, ≈30° travel).
- Robot still moves **backward** despite `cmd_vx = +0.2`.
- Loop stalls persist (216ms, 168ms), triggering cascading recovery events.
- Multiple recovery triggers within the 12-second telemetry window.

## Analysis

### Issue 1: `vel_x` hardcoded to 0.0 (by design from v6)
- `_update_vel_estimate()` zeroes `_lin_vel[0]` on every step (line 1059 of `pug_rl_node.py`).
- This was an intentional fix from v6: at 4–5° persistent roll, IMU gravity-leak corrupts the X-axis integration, causing the estimate to drift to −0.71..+0.42 m/s range even when stationary.
- **Consequence:** The RL policy receives `vel_x = 0.000` at every step. It sees the commanded velocity `cmd_vx = 0.2` and a zero estimate, meaning it always perceives maximum forward velocity error.
- The policy was trained in Isaac Lab with a working velocity estimate. Without it, the policy has no closed-loop velocity feedback and outputs large, uncalibrated delta_thigh values (e.g., `delta_thigh[rf] = -0.98`, nearly saturating the action space).
- A large negative `delta_thigh` for RF makes `curr_amp_rf = 0.35 - 0.98 = -0.63 rad` (negative amplitude), which geometrically inverts the RF swing direction → robot moves backward.

### Issue 2: Amplitude fix confirmed working
- FL_thi PWM range: [666, 790], span = **124 PWM** (previously 84 PWM in v16).
- Predicted from `THIGH_AMP = 0.35 rad`: 167 PWM. Actual 124 PWM because policy delta_thigh partially reduces the amplitude.
- All within safe physical limits [260, 855]. ✅

### Issue 3: Loop stalls (216ms) cause missed control cycles
- Loop stalls persist from earlier runs. Stall at step 270 triggers recovery immediately after.

## Root Cause Summary
The robot moves backward because the policy receives `vel_x = 0` every step. With no velocity feedback, it cannot distinguish forward from backward motion. It outputs large negative `delta_thigh` for some legs (saturating at -0.98), which geometrically inverts the swing direction and produces net backward locomotion.

## Next Steps
To fix backward motion without enabling the corrupted IMU integrator, two options:
1. **Feed synthetic vel_x from IMU pitch:** At near-steady-state locomotion, forward velocity correlates with pitch angle change. A simple linear model `vel_x ≈ -K_pitch * d(pitch)/dt` could provide rough directional feedback.
2. **Fix the observation to match training distribution:** During Isaac Lab training, `vel_x` was estimated from the VE model. If we always pass `vel_x = cmd_vx` (the commanded velocity) instead of 0, the policy sees a "goal" rather than an error, which may produce better behavior.
3. **Try passing `vel_x = cmd_vx` as a proxy:** Assume the robot is moving at its commanded speed — the policy's velocity-tracking error becomes 0, giving it a neutral starting point. This avoids the permanently-wrong-error that the zeroed estimate creates.
