# Hardware Debugging Chronicle & Milestone History (`v3`–`v192`)

> Chronological summary of hardware debugging runs, resolved sim-to-real root causes, and development milestones. Individual raw run folders (`v3`–`v192`) and detailed per-run notes live in [`README.md`](README.md).

---

## 1. Key Milestone Log (`v3` $\to$ `v192` & Mitigation Suite)

| Run | Steps / Duration | Key Finding & Fix |
|---|---|---|
| `v3` | `1057` / `57 s` | First run without falls after sign + `default_joint_pos` fixes; exposed `vz` gravity leak (Bug 9), `42 rad/s` gyro vibration (Bug 10), and hip yaw bias (Bug 11). |
| `v4` | `1722` / `95 s` | Exposed recovery-exit residual `vel_est` loop (Bug 12), gait ID duty bug (Bug 13), and inverted `K_ROLL` sign (Bug 14); added servo poll verification & `pwm_delta` stuck-servo gate. |
| `v9–v13` | `—` / `30 Hz` | Fixed rear leg mirroring (`v9`), removed double `FRONT_THIGH_OFFSET` stalling chassis (`v11->v12`), added 2.0× calf four-bar linkage boost (`v13`). |
| `v23–v29` | `—` / `30 Hz` | Fixed startup thigh kick (`HW_THIGH_SCALE 2.8->0.90`), eliminated Step-1 EMA snap by seeding `_pwm_cmd_prev` from standup PWM, and identified the ~100-PWM hip spline encoder offset mirage. |
| `v40–v45` | `—` / `30 Hz` | Fixed recovery loop desync (`v40–v42`), decoupled rear calf stance vs. swing depth (`v43`), aligned Trot duty factor (`v45`). |
| `v46–v56` | `648–1628` / `32–68 s` | First RL walk (`v49`: `55.1 s`, `83%` vx tracking); added 3-sample gyro median filter eliminating STM32 chatter recoveries (`v54`). |
| `v60–v68` | `705–1044` / `23–44 s` | **16-dim PMTG** (`v60`) eliminated circling exploit; fixed calf diagonal asymmetry (`v61`) and GPO beta iteration bug (`v62–v67`); lowered `PMTG_CALF_AMP_MAX` (`v68`). |
| `v69–v70` | `1443–1577` / `67–88.5 s` | Validated hip penalty (`v69`) and ONNX SYNLOCO-VE integration (`v70` Run 2: `88.5 s`). |
| `v90–v111` | `—` / `20–30 Hz` | Fixed `57×` gyro `deg/s->rad/s` bug (`v90`), thigh polarity (`v92`), diagonal offset balancing (`v97–v98`), calf directions (`v100–v102`), prepos CPG freeze (`v101`), and offset dominance (`v111`). |
| `v127–v131` | `476–1143` / `25–60 s` | Unified hardware-semantic thigh commands ([video](v127_cpg_only/2026-10-12.mp4)); `v131` achieved first `~49.7 s` straight-line stride (`+0.8°/s` yaw drift, 0 recoveries). |
| `v132–v137` | `634–1328` / `32–69 s` | Tuned dynamic cadence (`1.00–1.25 s`), expanded rear ground clamps eliminating `66% -> 0%` stance saturation (`v137`: `59.1 s`, 0 recoveries), archived loop jitter (`50.00 ms` mean, `p95=52.95 ms`). |
| `v138–v152` | `618–915` / `31–46 s` | Swept `k_roll`, prevented rear knee swing strikes (`v140`), fixed inverted differential thigh steering polarity (`v148–v149`), cut roll/pitch variance (`v152`). |
| `v154–v156` | `—` / `30.4 s` | Exploratory Phase 2 pilots (superseded by 36-trial factorial campaign in [`data/from_robot_raw/`](../data/from_robot_raw/)). |
| **`v157–v158`** | **Omni + Trim** | Validated analytical CPG omni steering (`+0.32/-0.24 rad/s` pivot), stationary stance gate (`Bug 26`), bilateral observer mirroring (`Bug 27`), async JSONL logger (`<5 µs`), and `yaw_trim=-0.10` ([`v157`](v157_dynamic_key/), [`v158`](v158_dynamic_key/)). |
| **`v159–v182`** | **Stage 2B Nav** | Deployed 4 Hz `highlevel_nav_policy.onnx` + 10 Hz safety reflexes + clear-corridor deadband filter with 0 recoveries ([`v160`](v160_high_level_control/), [`v179`](v179/)). |
| **`v183–v192`** | **Verified 30 s (`trial108`)** | Deployed asymmetric rear-swing policy (`cb35c235`), fixed IMU `+90° CCW` XY swap (`v183->v185`), `15 ms` move ramp, `duty=0.66`, `calf_scale_rear=0.72` (`v185->v189`), and closed-loop Z-gyro bias + heading/rate yaw control (`v192`: **`+1.36°` end yaw drift over 30 s, 0 recoveries**, [`v192 README`](v192_verified_30s_yaw_trim_0.07/README.md)). |
| **Mitigation Suite** | **Load + 8-Trial ABBA** | Matched-voltage standing-load Step-0/40-Hz suite ([`matched_voltage_summary.json`](../data/mitigation_suite/matched_voltage_summary.json)) + post-clamp observer (`~observer_use_post_clamp=True`) & counterbalanced ABBA validation ([`runway_abba_summary.json`](../data/mitigation_suite/runway_abba_summary.json)). |

---

## 2. Highlighted Root-Cause Bug Fixes (`v3`–`v192`)

- **Bugs 9–14 (`v3–v4`):** Zeroed `lin_vel[2]` after gravity subtraction (`vz` stuck at `-1.5 m/s`); clipped gyro chatter at `±15 rad/s`; zeroed `_lin_vel` on recovery exit; restored `gait_id`-dependent duty factor; aligned `K_ROLL` sign with Isaac Lab; added stand-up servo polling check and stuck-servo `pwm_delta` recovery gate.
- **Bugs 23–24 (`v23–v29`):** Restored `HW_THIGH_SCALE = 0.90`; seeded `_pwm_cmd_prev` with stand-up PWM to prevent Step-1 snap; proved constant `~100` hip encoder offset is mechanical spline alignment (`~395 / ~595` readback at physical neutral `500`), not tracking error.
- **Bugs 25–27 & Async Telemetry (`v157–v158`):**
  - Initialized `_imu_pub` & `_attitude_yaw` before starting IMU polling thread (`Bug 25`).
  - Added stationary stance gate pausing $\dot{\theta}_i$ and ramping `motion_scale` to zero when `_cmd_speed < 1e-3` (`Bug 26`).
  - Applied Isaac left-side mirroring `isaac_obs_sign = [1,1,1,1, -1,-1, 1,1, -1,-1, 1,1]` to software observer observations, restoring symmetric left/right pivoting (`Bug 27`).
  - Added non-blocking `queue.Queue` telemetry writer (`< 5 µs` enqueue in `20 Hz` loop).
- **Bugs 28–29 & Yaw Stabilization (`v183–v192`):**
  - Fixed `+90° CCW` IMU XY frame rotation (`_raw_imu_xy_to_ros(-y, x)` + rotated biases), eliminating `+12.56°` phantom roll bias (`Bug 28`).
  - Set `15 ms` servo move time, `duty=0.66`, `calf_scale_rear=0.72`, `calf_swing_limit_rear=0.28`, `calf_stance_pwm_margin=12.0`, and `thigh_offset_trim_front/rear=-0.10/-0.16` (`Bug 29`).
  - Added startup Z-gyro bias + stand-up yaw lock + `_compute_effective_yaw()` (`yaw_trim=-0.0775`, `k_yaw_heading=0.80`, `k_yaw_rate=0.40`), plus post-clamp observer inversion `_pwm_to_ctrl_angles()` and direct `stand.d6a` startup torque hold.

---

## 3. Project Evolution Checklist

| Phase / Milestone | Status |
|---|---|
| MuJoCo / SB3 baseline, Hopper CPG open-loop gaits, & SYNLOCO-VE (ONNX) | ✅ Done (Archived in [`pug_rl/`](../pug_rl/README.md)) |
| Hardware Characterization (`17` unloaded + `480` Step-0 + standing-load sweeps) | ✅ Done |
| Migration to Isaac Lab (`16-dim` PMTG MLP, `ActuatorNetMLP`, `RTX LiDAR`) | ✅ Done ([`ISAAC_LAB_MIGRATION.md`](../docs/ISAAC_LAB_MIGRATION.md)) |
| H1–H3 Automated Validation + 36-Trial Factorial Benchmark + ABBA Mitigation Suite | ✅ Done ([`HARDWARE_BENCHMARKS.md`](../docs/HARDWARE_BENCHMARKS.md)) |
| Stage 1 Verified Omnidirectional Hardware Deployment (`v192`, 30 s, 0 recoveries) | ✅ Done |
| Stage 2A/2B Autonomous LiDAR Obstacle Avoidance (`highlevel_nav_policy.onnx`) | ✅ Done |
| Wi-Fi Offloaded 2D SLAM (`12 m` MS200), AMCL/A* Navigation & Deadman Teleop | ✅ Done ([`laptop_nav/README.md`](../laptop_nav/README.md)) |
| Output-link `AS5600` encoders + AprilTag overhead runway ground truth | 🔲 Next (Planned) |

