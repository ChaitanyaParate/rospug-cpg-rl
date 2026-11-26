# ROS Melodic Catkin Workspace (`src/`)

This directory is the on-robot **ROS Melodic** catkin workspace (`Ubuntu 18.04`, Jetson Nano) for deploying the Hiwonder ROSpug quadruped.

## Upstream Attribution

The base ROS packages (`pug_description`, `pug_driver`, `pug_peripherals`, `pug_navigation`, `pug_slam`, `pug_app`, `pug_example`, `pug_tutorial`, `lab_config`, and base `pug_bringup`) are cloned from **[Hiwonder/ROSpug](https://github.com/Hiwonder/ROSpug)**, with our CPG-RL locomotion, autonomous LiDAR navigation, and Wi-Fi SLAM offload extensions tracked cleanly on top.

## Key Runtime Packages & Entrypoints

| Path | Role |
|---|---|
| [`pug_bringup/scripts/pug_rl_node.py`](pug_bringup/scripts/pug_rl_node.py) | Main 20 Hz Stage 1 CPG-RL locomotion node (ONNX Runtime, `+90° CCW` IMU fix, bilinear/1st-order software observer, post-clamp PWM inversion, yaw stabilization, async JSONL telemetry) |
| [`pug_bringup/scripts/visualize_gaits.py`](pug_bringup/scripts/visualize_gaits.py) | Sibling Hopf CPG generator & gait trajectory visualizer |
| [`pug_bringup/scripts/pug_highlevel_controller.py`](pug_bringup/scripts/pug_highlevel_controller.py) | Stage 2A classical reactive PID + Stage 2B 4 Hz ONNX autonomous LiDAR navigator (`[-100°, +100°]`, `3.5 m` range, `10 Hz` `< 0.22 m` safety reflex) |
| [`pug_bringup/scripts/pug_wifi_bridge_robot.py`](pug_bringup/scripts/pug_wifi_bridge_robot.py) | Lightweight binary UDP bridge (`PIMU`/`PSCN` $\to$ `:55001`, `PCMD` $\leftarrow$ `:55002`) with on-board Stage 2B RL obstacle-avoidance & disconnect fallback |
| [`pug_bringup/launch/pug_rl_hw.launch`](pug_bringup/launch/pug_rl_hw.launch) | Primary hardware Stage 1 CPG-RL launch (`v192` trims, observer toggle, dynamic `/cmd_vel` option) |
| [`pug_bringup/launch/pug_highlevel_nav.launch`](pug_bringup/launch/pug_highlevel_nav.launch) | On-board Stage 2A/2B LiDAR navigation launch (`mode:=neural\|classical`) |
| [`pug_bringup/launch/pug_hw_wifi_offload.launch`](pug_bringup/launch/pug_hw_wifi_offload.launch) | Jetson-side Wi-Fi SLAM & Nav offload launch (`12.0 m` MS200 filter via [`pug_bringup/config/laser_filter_slam.yaml`](pug_bringup/config/laser_filter_slam.yaml) + Stage 1 CPG-RL + UDP bridge) |
| [`pug_bringup/scripts/exported/`](pug_bringup/scripts/exported/) | Deployed Stage 1 (`policy.onnx`), VE (`ve_best_scripted.onnx`), and Stage 2B artifacts |
| [`pug_bringup/scripts/exported_high_level_control/`](pug_bringup/scripts/exported_high_level_control/) | Standalone Stage 2B navigation ONNX policy (`highlevel_nav_policy.onnx`) |
| [`pug_description/`](pug_description/) & [`pug_driver/`](pug_driver/) | Upstream URDF/meshes + Hiwonder STM32/LX-16A/HTS-30HS driver packages with hardware fixes |

## Custom Modifications Over Upstream `Hiwonder/ROSpug`

- **Added in `src/`:**
  - `pug_bringup/config/laser_filter_slam.yaml`
  - `pug_bringup/launch/{pug_rl_hw.launch, pug_highlevel_nav.launch, pug_hw_wifi_offload.launch}`
  - `pug_bringup/scripts/{pug_rl_node.py, visualize_gaits.py, pug_highlevel_controller.py, pug_wifi_bridge_robot.py, exported/, exported_high_level_control/}`
  - `pug_description/{launch/gazebo_rl.launch, launch/gazebo_tune.launch, worlds/zero_gravity.world}`
- **Edited in `src/`:**
  - `pug_bringup/{CMakeLists.txt, package.xml}`
  - `pug_description/{urdf/pug.urdf.xacro, urdf/pug.gazebo.xacro, config/gazebo_control.yaml}`
  - `pug_driver/pug_control/scripts/pug_node.py`
  - `pug_tutorial/scripts/base_control_course/demo01_trot_gait.py` *(and removed `pug_peripherals/launch/oled_display.launch`)*

