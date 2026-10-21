# Hardware Run v51
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.


| Field | Value |
|---|---|
| **Log file** | `pug_rl_20230302_210210.jsonl` |
| **Date** | 2023-03-02 21:02:10 |
| **Duration** | 33.5 s |
| **Steps** | 791 |
| **Avg loop rate** | 23.6 Hz (target: 30 Hz; gap ≈ 42.3 ms) |
| **Model** | `policy.onnx` (model_4000 / run37) |
| **Command velocity** | vx = 0.2 m/s, vy = 0.0, yaw = 0.0 (ramped from 0.005 m/s) |
| **Battery voltage start** | Not recorded (−1.0 mV — battery topic not yet available at launch time) |
| **Neutral offsets** | All zeros (no custom offsets applied) |
| **Recovery gate triggered** | **YES — 3 times** |

## Recovery Gate Events

The recovery gate fired **3 times** during this run, each triggered by a
gyroscope spike consistent with bus chatter (not a physical fall):

| Event | Step | Wall time | Peak gyro before trigger | Duration in recovery |
|---|---|---|---|---|
| 1 | 256 | 10.76 s | 139.7 rad/s | ~0.66 s (steps frozen at 256) |
| 2 | 473 | 20.71 s | 92.3 rad/s | ~0.69 s (steps frozen at 473) |
| 3 | 687 | 30.34 s | 138.2 rad/s | ~0.74 s (steps frozen at 687) |

In all three cases the pattern is identical:
- Gyro spikes to 60–140 rad/s for 1–3 frames
- Roll/pitch return to ±5° within 0.5 s of the trigger
- The robot did **not** fall; the spike is a bus-chatter artifact on the IMU

## IMU / Orientation Statistics

| Metric | Value |
|---|---|
| Roll range | −35.3° to +40.4° |
| Pitch range | −46.6° to +29.9° |
| Max |roll| outside recovery | large during gyro spikes (bus chatter, not tilt) |
| Max gyro magnitude | 141.6 rad/s at step 398 (bus chatter spike, recovery_mode=False) |

The very high gyro readings (>30 rad/s) are IMU noise artefacts from simultaneous
servo bus traffic, **not** physical rotation. The robot's actual attitude was
stable (roll/pitch < 10°) when the spikes subsided.

## Latency

| Metric | Value |
|---|---|
| Inference latency (mean) | 0.41 ms |
| Inference latency (max) | 6.08 ms |
| Step latency (mean) | 9.00 ms |
| Step latency (max) | 41.76 ms |

## PWM Tracking

| Metric | Value |
|---|---|
| Mean |PWM delta| (cmd vs actual) | 22.0 counts |
| Max |PWM delta| | 119 counts |

22 counts ≈ 5.3° of tracking error at the servo (≈ 1000 counts = 240°).
This is consistent with the four-bar linkage backlash characterised in the
`DATA/02_fourbar_linkage/` measurements.

## Notes

- **Battery voltage not logged** at start/end: the `/ros_robot_controller/battery`
  topic was not publishing at node launch (−1.0 placeholder). This is the M9
  issue that has since been fixed in `pug_rl_node.py`.
- This run used **model_4000** (`run37`), same as v49 and v50, with the Phase
  Encoding fix applied.
- The velocity command was ramped from 0.005 → 0.2 m/s over the first ~2 s
  (standard accel limiter).
- **Gait**: Pure TROT, CPG ω = 7.854 rad/s (1.25 Hz step frequency).
