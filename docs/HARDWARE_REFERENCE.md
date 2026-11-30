# Hardware Platform, Calibration & Deployment Reference

Detailed hardware specifications, servo/IMU conventions, PMTG parameter envelopes, and companion training/simulation commands for **ROSpug**.

> For verified 30 s straight-line run metrics (`v192`), see [`hardware_run_log/v192_verified_30s_yaw_trim_0.07/README.md`](../hardware_run_log/v192_verified_30s_yaw_trim_0.07/README.md).  
> For ONNX observation/action dimensionality contracts, see [`docs/ARTIFACT_CONTRACT.md`](ARTIFACT_CONTRACT.md) and [`MATHEMATICS.md`](../MATHEMATICS.md).

---

## 1. Robot Platform & Compute

| Component | Specification |
|---|---|
| **Robot** | Hiwonder ROSpug (12-DOF quadruped, `1.65 kg`) |
| **Actuators** | 12× Hiwonder HTS-30HS serial bus servos (`30 kg·cm / 2.94 N·m` stall @ `12 V`, `10.47 rad/s` no-load, `0–240°` / `0–1000` PWM) |
| **Power** | `11.1 V` 3S LiPo (`9.6–12.6 V`; measured `50–170 mV` sag under 12-servo hold) |
| **On-Board Compute** | NVIDIA Jetson Nano (`Ubuntu 18.04`, ROS Melodic, `20 Hz` ONNX Runtime control loop) |
| **LiDAR** | Oradar MS200 pulsed ToF (`10 Hz`, `0.05–20 m` driver / `0.20–12.0 m` SLAM filter / `0.12–3.5 m` Stage 2B RL) |
| **Offload / Dev PC** | Ubuntu 24.04, ROS 2 Jazzy (`laptop_nav/` SLAM/AMCL/A* offload) + NVIDIA Isaac Lab (`RTX 5050`) |

---

## 2. Active Deployment Configuration (`v185–v192`)

### PMTG Absolute Amplitude Bounds (`16-dim` Action Space)
| Joint | Min | Max | Notes |
|---|---|---|---|
| **Hip** | `0.0 rad` | `0.20 rad` | Signed modulation (`[-0.20, +0.20]`); `pmtg_hip_command_limit = 0.15 rad` |
| **Thigh** | `0.06 rad` | `0.35 rad` | Positive forward amplitude |
| **Calf** | `0.38 rad` | `0.46 (F) / 0.75 (R) rad` | Asymmetric policy envelope; HW swing clipped by `0.30` F / `0.28` R |
| **Thigh Offset** | `0.0 rad` | `0.20 rad` | Dynamic fore-aft shift (paired with HW trims `front=-0.10`, `rear=-0.16 rad`) |

Calibrated per-leg mechanical end-stop envelopes (relative to neutral with 30-PWM margin): LF `[-0.5960, +0.4583]`, RF `[-0.7847, +0.6002]`, LB `[-0.4408, +0.5199]`, RB `[-0.5401, +0.6100]` rad.

### Active Calf PWM Bounds & Cadence (`pug_rl_hw.launch` / `pug_highlevel_nav.launch`)
| Parameter | Default Value | Purpose |
|---|---|---|
| `trot_period_s` / `trot_duty_factor` | `1.25 s` / `0.66` | Prevents 2-leg diagonal roll topple at `20 Hz` (`v185 -> v192`) |
| `calf_scale_front` / `calf_scale_rear` | `1.00` / `0.72` | Asymmetric rear swing scaling |
| `calf_swing_limit_front` / `rear` | `0.30` / `0.28 rad` | Prevents rear swing ground knee strikes |
| `calf_stance_pwm_margin` | `12.0 PWM` | Ground stance limits (`536 R / 464 L` around `524 / 476` neutrals; active bounds: FR `[340, 536]`, FL `[464, 660]`, BR `[345, 536]`, BL `[464, 620]`) |
| `thigh_offset_trim_front` / `rear` | `-0.10` / `-0.16 rad` | Balances sagittal pitch (`-3.01°` mean in `v192`) |
| `k_roll` | `0.35` | Proportional roll compensation (matches sim) |
| `yaw_trim` / `k_yaw_heading` / `k_yaw_rate` | `-0.0775` / `0.80` / `0.40` | Stage 1 yaw stabilization (`pug_highlevel_nav.launch` uses `0.0 / 0.30` for heading/rate) |
| Servo move ramp | `min(0.015, dt)` (`15 ms`) | Eliminates `55 ms` trajectory damping |
| `observer_type` / `~observer_use_post_clamp` | `nominal_1st_order` / `True` | `_pwm_to_ctrl_angles()` feeds post-clamp PWM into software observer; startup holds torque directly at `stand.d6a` |

### Sign Convention & IMU Frame Mapping (`v185+`)
- **Servo signs:** Do not copy Isaac Lab's mirrored `THIGH_SIGN` / `CALF_SIGN` constants verbatim; `pug_rl_node.py` uses unified forward-positive thigh commands and converts left/right PWM polarity plus per-leg cubic calf calibration maps inside `_action_to_pwm()`.
- **IMU XY Rotation:** `pug_rl_node.py` converts `g -> m/s²`, `deg/s -> rad/s`, rotates XY **`+90° CCW`** via `_raw_imu_xy_to_ros(x, y) -> (-y, x)` (`raw +X = Left`, `raw +Y = Backward`), subtracts rotated biases (`IMU_GYRO_BIAS = [-0.0015, 0.0147, -0.0013]` rad/s, `IMU_ACCEL_BIAS = [-0.730, 0.081, 0.000]` m/s²), and zeroes startup Z-gyro bias (`_imu_gyro_z_bias`).

---

## 3. Measured Actuator & Chassis Characterization Tables

> Unloaded full dataset: `DATA/01_actuator_characterisation/hw_characterisation_all_tests.json` (see [`pug_rl/HW_CHARACTERISATION_README.md`](../pug_rl/HW_CHARACTERISATION_README.md) & [`data/actuator_calibration/actuator_data_collection.md`](../data/actuator_calibration/actuator_data_collection.md)).  
> Standing-load vs. unloaded characterization: [`data/mitigation_suite/matched_voltage_summary.json`](../data/mitigation_suite/matched_voltage_summary.json).

### Communications & Dynamics Summary
| Metric | Value | Notes |
|---|---|---|
| Sequential 12-servo Python poll | `20.1 ms/servo` (`~241 ms` total) | Exceeds 50 ms budget $\to$ software observer used during RL |
| Motion onset dead time ($t_\text{onset}$) | `38.8–47.4 ms` (`45.7 ms` mean @ $D=50\text{ ms}$) | Uniform across joint groups |
| 50% rise time $`t_{50\%}(D)`$ (whole-body) | `58.95 + 0.350 * D` ms | 90% settling at `D=50 ms`: `107.5 ± 16.9 ms` |
| Servo `-3 dB` Bode bandwidth | `5.5 Hz` | Shared across hips, thighs, calves |
| Four-bar external output play (calves) | `0.052–0.087 rad` (`3–5°`) | ~250× internal servo gear slop (`0.00147 rad`) |
| Cubic polynomial calf MAE | `0.0157 rad` (`0.90°`) | Static check MAE `0.666°` |
| Loaded 40 Hz periodic lag increase | `+36.81 ± 21.32 ms` | Matched-voltage `in_air -> on_ground_standing` |

### Servo ID Mapping, URDF Limits & Validated Neutral Rest Angles
| Joint (Servo ID) | URDF Limits (rad / deg) | Rest Angle (rad / deg) | Raw Static IMU Summary ($n=249$, pre-rotation) |
|---|---|---|---|
| `FR_hip` (1) / `FR_thigh` (2) / `FR_calf` (3) | `±0.6` (`±34.4°`) / `±1.2` (`±68.8°`) / `±1.5` (`±85.9°`) | `-0.4147` / `+0.0063` / `-0.1005` | Raw X Gyro Bias: `+0.0147 ± 0.0040` rad/s |
| `FL_hip` (4) / `FL_thigh` (5) / `FL_calf` (6) | `±0.6` / `±1.2` / `±1.5` | `+0.4147` / `-0.0063` / `-0.1047` | Raw Y Gyro Bias: `+0.0015 ± 0.0063` rad/s |
| `BR_hip` (7) / `BR_thigh` (8) / `BR_calf` (9) | `±0.6` / `±1.2` / `±1.5` | `-0.4231` / `+0.0063` / `+0.1047` | Raw Z Gyro Bias: `-0.0013 ± 0.0081` rad/s |
| `BL_hip` (10) / `BL_thigh` (11) / `BL_calf` (12) | `±0.6` / `±1.2` / `±1.5` | `+0.4273` / `-0.0063` / `+0.1005` | Raw Y Accel Bias: `+0.730 ± 0.045` m/s² |

**Physical Ground-Truth Directions (`0–1000` PWM $\approx$ `238.7` counts/rad):**
- **Thighs:** `ID 2, 8` (right) `< 500 = Back, > 500 = Front`; `ID 5, 11` (left) `< 500 = Front, > 500 = Back`.
- **Calves:** `ID 3, 9` (right) `< 500 = Up, > 500 = Down`; `ID 6, 12` (left) `< 500 = Down, > 500 = Up`.
- **Hips (`ctrl -> PWM`):** `ID 1` (`-ctrl`), `ID 4` (`+ctrl`), `ID 7` (`+ctrl`), `ID 10` (`-ctrl`).

---

## 4. Common ROS Hardware Overrides & Companion Workflows

### Stage 1 / Stage 2 Hardware Launch Overrides (on Jetson)
```bash
# Stop background auto-start service first if running
sudo systemctl stop pug_bringup.service && sudo killall -9 rosmaster roslaunch python python3

# Stage 1 forward walk with common overrides
roslaunch pug_bringup pug_rl_hw.launch yaw_trim:=-0.0775 k_yaw_heading:=0.80 k_yaw_rate:=0.40 cmd_vx:=0.20

# Enable Stage 1 with Calibrated 2nd-Order Observer / VE / Recovery gate / Open-loop CPG
roslaunch pug_bringup pug_rl_hw.launch observer_type:=calibrated_2nd_order
roslaunch pug_bringup pug_rl_hw.launch use_learned_ve:=true
roslaunch pug_bringup pug_rl_hw.launch enable_recovery_gate:=true
roslaunch pug_bringup pug_rl_hw.launch open_loop:=true

# Stage 2B / 2A on-board autonomous navigation
roslaunch pug_bringup pug_highlevel_nav.launch mode:=neural     # 4 Hz ONNX + 10 Hz reflex
roslaunch pug_bringup pug_highlevel_nav.launch mode:=classical  # 5-zone reactive + IMU heading PID

# Logs saved to:
ls ~/pug_rl_logs/*.jsonl
```

### Companion Isaac Lab Training (`rospug_isaac_lab`)
Training environments and PPO configs live in [`ChaitanyaParate/rospug_isaac_lab`](https://github.com/ChaitanyaParate/rospug_isaac_lab) (`isaac-lab-setup` branch, tested commit `a7bdd6e`):
```bash
source ~/isaacsim-env/bin/activate && cd ~/rospug
python scripts/rsl_rl/train.py --task Template-Rospug-Direct-v0 --headless
python scripts/rsl_rl/play.py --task Template-Rospug-Direct-v0 --load_run <RUN> --checkpoint model_2000.pt
# Note: Exported actor ONNX embeds EmpiricalNormalization — pass raw observations at deployment.
```

### Gazebo Local Simulation & Isaac Sim URDF Import
```bash
# ROS Melodic Gazebo simulation (on workstation with catkin workspace built)
cd ~/rospug-cpg-rl && source devel/setup.bash
roslaunch pug_bringup pug_rl_hw.launch sim:=true                  # or add open_loop:=true
```
For NVIDIA Isaac Sim, import [`isaac_sim_assets/pug.urdf`](../isaac_sim_assets/pug.urdf) with **Fix Base Link = FALSE**, **Joint Drive = Position**, and set actuator low-pass filter $\tau = 0.029\text{ s}$ (`5.5 Hz` hardware bandwidth), damping `0.8 N·m·s/rad`, and armature `0.002 kg·m²`.

