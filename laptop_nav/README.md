# ROSpug Wi-Fi Offloaded 2D SLAM & Navigation (`laptop_nav/`)

Self-contained laptop-side ROS 2 Jazzy offload suite for running `slam_toolbox`, `nav2_amcl`, `nav2_map_server`, and `rospug_sim` navigation/visualization over Wi-Fi while the Jetson Nano runs only Stage 1 CPG-RL locomotion, Oradar MS200 LiDAR, IMU, and local Stage 2B RL obstacle-avoidance fallback.

Zero files in `/home/chaitanya/rospug_sim_deployment` or `/home/chaitanya/rospug` are modified.

---

## Architecture & Wire Protocol

- **Jetson Nano (`192.168.149.1`, ROS 1 Melodic, Python 3.6+ in `rl_venv`):**
  - [`src/pug_bringup/scripts/pug_wifi_bridge_robot.py`](../src/pug_bringup/scripts/pug_wifi_bridge_robot.py)
  - [`src/pug_bringup/launch/pug_hw_wifi_offload.launch`](../src/pug_bringup/launch/pug_hw_wifi_offload.launch)
  - [`src/pug_bringup/config/laser_filter_slam.yaml`](../src/pug_bringup/config/laser_filter_slam.yaml)
  - Launches `oradar_scan` directly at `12.0 m` (`0.20–12.0 m`, rear chassis blind mask `[2.0, 4.28] rad`) independently of `pug_peripherals` so `pug_peripherals`' `2.5 m` Stage 2B limit does not clip SLAM (while on-board Stage 2B RL still clamps its 36-sector obs to `3.5 m`).
  - Streams binary UDP to laptop `:55001` (`PIMU` 56 B `<4sId10f` up to `50 Hz`, `PSCN` `40+2*N` B `<4sId5fHH` + `uint16[]` mm @ `10 Hz`) and receives `PCMD` (`32 B`, `<4sId3fI` @ `20 Hz`) on `:55002`, auto-locking the laptop IP.
  - **Local Stage 2B RL Fallback (`fallback_mode:=rl_avoid`):**
    1. Laptop `FLAG_ESTOP` (`flags & 1`) always stops immediately (`[0, 0, 0]`).
    2. An idle robot stays stopped on Wi-Fi disconnect (never starts walking uncommanded).
    3. While walking forward, if a close obstacle (`< 0.30 m` front) appears under Wi-Fi lag or Wi-Fi drops mid-walk (`> 0.4 s`), Jetson switches to on-board Stage 2B ONNX obstacle avoidance (`highlevel_nav_policy.onnx` @ `4 Hz` + `< 0.22 m` critical reflex pivot `wz = ±0.30`), halting cleanly after `fallback_max_duration_s` (`5.0 s`) if Wi-Fi stays disconnected.
- **Laptop (`192.168.149.98`, Ubuntu 24.04 + ROS 2 Jazzy):**
  - [`wifi_bridge_laptop.py`](wifi_bridge_laptop.py): unwraps `[0, 2π)` MS200 scans into monotonic `[-π, +π)` centered at `0 rad` front, converts `0` / `65535` / out-of-range rays to `inf`, suppresses isolated flying-pixel local extrema (`speckle_filter_jump_m:=0.25`, range-scaled so oblique/sparse walls remain intact), restamps all messages with laptop wall clock, integrates calibrated IMU yaw (with stationary ZUPT yaw-drift lock `zupt_gyro_thresh:=0.015 rad/s`) + scaled body velocity (`odom_vx_scale:=0.85`, `odom_vy_scale:=0.80`), broadcasts `odom -> base_link` TF synced to both IMU and every `/scan_rplidar` stamp, publishes with `RELIABLE + VOLATILE` QoS, and logs `max_r` live every 5 s.
  - [`teleop_hold.py`](teleop_hold.py): deadman keyboard controller (Tk window with OS key-press/release + `45 ms` X11 repeat debounce, auto-stop on focus loss, and `--terminal` fallback) publishing `20 Hz` `/cmd_vel` only while keys are held.
  - [`config/slam_toolbox_hw.yaml`](config/slam_toolbox_hw.yaml): tuned for physical 450-ray MS200 + legged odometry (`min_laser_range: 0.25`, `max_laser_range: 12.0`, `min_pass_through: 1` for 5 cm cells beyond `3.5 m`, `minimum_travel_distance: 0.15`, `minimum_travel_heading: 0.15`).
  - [`launch/hw_offload.launch.py`](launch/hw_offload.launch.py): defaults to `mode:=teleop enable_slam:=true use_sim_time:=false`.

---

## Files in `laptop_nav/`

| File | Purpose |
|---|---|
| [`wifi_bridge_laptop.py`](wifi_bridge_laptop.py) | UDP $\leftrightarrow$ ROS 2 bridge, `[0, 2π) -> [-π, +π)` scan unwrapping, range-aware speckle filter, ZUPT odom + TF |
| [`teleop_hold.py`](teleop_hold.py) | Hold-to-move deadman keyboard teleop (`Tk` GUI default + `--terminal` fallback) |
| [`launch/hw_offload.launch.py`](launch/hw_offload.launch.py) | Standalone ROS 2 Jazzy launch (`bridge + laser_filters + ray viewer + slam_toolbox OR AMCL + navigation_node + rviz2`) |
| [`config/slam_toolbox_hw.yaml`](config/slam_toolbox_hw.yaml) | Hardware `slam_toolbox` mapping config (`0.25–12.0 m`, `min_pass_through: 1`) |
| [`config/amcl_hw.yaml`](config/amcl_hw.yaml) | Saved-map `nav2_amcl` + `map_server` parameters (`OmniMotionModel`) |
| [`config/rospug_hw_params.yaml`](config/rospug_hw_params.yaml) | Hardware `navigation_node` (`front_stop_dist: 0.28`, `allow_crab: true`, `max_cmd_vy: 0.08`, `wait_for_goal: true`) & ray viewer params |
| [`run_hw_offload.sh`](run_hw_offload.sh) | One-command laptop launcher (clears venvs, sources Jazzy + `rospug_sim_deployment`, forwards args) |
| [`run_teleop.sh`](run_teleop.sh) | One-command deadman teleop launcher |
| [`maps/`](maps/.gitkeep) | Directory for saved `.yaml` / `.pgm` room maps |

---

## Bringup Checklist

### 0. Deploy Robot Files to Jetson Nano
```bash
cd /home/chaitanya/rospug-cpg-rl
bash scripts/deploy/sync_to_robot.sh
```

### 1. Start Jetson + Laptop SLAM Stack (Stationary Bench Check)
On Jetson Nano:
```bash
roslaunch pug_bringup pug_hw_wifi_offload.launch laptop_ip:=192.168.149.98
```
*(Or `sensors_only:=true` to run LiDAR + bridge without motors.)*

On Laptop (defaults to `mode:=teleop enable_slam:=true`; sends zero motion until teleop keys are held):
```bash
bash /home/chaitanya/rospug-cpg-rl/laptop_nav/run_hw_offload.sh
```
Check in RViz2 that red `/scan_rplidar` wall outlines update cleanly and the terminal log prints `scan=~10Hz imu=~40Hz max_r=...m`.

### 2. Live 2D SLAM Room Mapping (Hold-to-Move Teleop)
In a second laptop terminal, start deadman teleop:
```bash
bash /home/chaitanya/rospug-cpg-rl/laptop_nav/run_teleop.sh
```
- **Hold** `W` / `Up` (forward `0.16 m/s`), `A` / `D` (crab L/R), `Q` / `Left` & `E` / `Right` (turn L/R), or combos like `W+Q`.
- **Release the key (or click away from the teleop window)** $\to$ robot stops immediately (`+`/`-` adjusts walk speed `0.08–0.26 m/s`; `SPACE` forces instant stop; `--terminal` forces terminal-only mode).

Walk slowly around the room until RViz2 shows a clean closed map, then save it:
```bash
source /opt/ros/jazzy/setup.bash
ros2 run nav2_map_server map_saver_cli -f /home/chaitanya/rospug-cpg-rl/laptop_nav/maps/room_map
```

### 3. Autonomous Navigation on Saved Map (AMCL + Global A*)
Stop the laptop SLAM terminal (`Ctrl+C`, keep Jetson running) and launch **localization + A* navigation** (`mode:=classical` first, then `mode:=neural`):
```bash
bash /home/chaitanya/rospug-cpg-rl/laptop_nav/run_hw_offload.sh \
    enable_slam:=false enable_localization:=true \
    map:=/home/chaitanya/rospug-cpg-rl/laptop_nav/maps/room_map.yaml \
    mode:=classical
```
In RViz2:
1. Click **2D Pose Estimate** to align the robot footprint on the saved map.
2. Click **2D Goal Pose** (or publish to `/goal_pose`) to start autonomous navigation (`wait_for_goal: true` holds stance until a goal arrives).

Switch to Stage 2B neural local obstacle avoidance + global A* with one flag:
```bash
bash /home/chaitanya/rospug-cpg-rl/laptop_nav/run_hw_offload.sh \
    enable_slam:=false enable_localization:=true \
    map:=/home/chaitanya/rospug-cpg-rl/laptop_nav/maps/room_map.yaml \
    mode:=neural
```

### 4. Calibration & Safety Overrides
- **Odom scale calibration:** Measure a straight `2 m` walk and adjust `odom_vx_scale:=0.85` / `odom_vy_scale:=0.80`.
- **Disable flying-pixel filter:** Pass `speckle_filter_jump_m:=0.0` to `run_hw_offload.sh`.
- **Emergency stop from laptop:**
  ```bash
  source /opt/ros/jazzy/setup.bash && ros2 topic pub -1 /wifi_bridge/estop std_msgs/msg/Bool "{data: true}"
  ```
- **Pure-stop fallback on Jetson (disable Stage 2B RL disconnect/avoidance fallback):**
  ```bash
  roslaunch pug_bringup pug_hw_wifi_offload.launch fallback_mode:=stop
  ```
