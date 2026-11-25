"""Standalone ROS 2 Jazzy Launch file for Wi-Fi offloaded ROSpug 2D SLAM & Navigation.

Lives completely inside /home/chaitanya/rospug-cpg-rl/laptop_nav/ and reuses unmodified
rospug_sim + ROS 2 Jazzy packages on the laptop.

Default first-run mode:
  mode:=teleop, enable_slam:=true, use_sim_time:=false

Examples:
  ros2 launch /home/chaitanya/rospug-cpg-rl/laptop_nav/launch/hw_offload.launch.py
  ros2 launch /home/chaitanya/rospug-cpg-rl/laptop_nav/launch/hw_offload.launch.py \
      enable_slam:=false enable_localization:=true map:=/home/chaitanya/rospug-cpg-rl/laptop_nav/maps/room_map.yaml mode:=classical
"""

from __future__ import annotations

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _as_bool(val: str) -> bool:
    return str(val).strip().lower() in ("1", "true", "yes", "on")


def _launch_setup(context, *args, **kwargs):
    laptop_nav_dir = Path(__file__).resolve().parent.parent
    bridge_script = laptop_nav_dir / "wifi_bridge_laptop.py"
    teleop_script = laptop_nav_dir / "run_teleop.sh"
    rospug_share = Path(get_package_share_directory("rospug_sim"))

    params_file = LaunchConfiguration("params_file").perform(context).strip()
    slam_params_file = LaunchConfiguration("slam_params_file").perform(context).strip()
    amcl_params_file = LaunchConfiguration("amcl_params_file").perform(context).strip()
    map_file = LaunchConfiguration("map").perform(context).strip()

    mode_arg = LaunchConfiguration("mode").perform(context).strip() or "teleop"
    enable_slam = _as_bool(LaunchConfiguration("enable_slam").perform(context))
    enable_localization = _as_bool(LaunchConfiguration("enable_localization").perform(context))
    if enable_slam and enable_localization:
        raise ValueError("enable_slam and enable_localization cannot both be true.")

    use_sim_time_str = LaunchConfiguration("use_sim_time").perform(context).strip() or "false"
    use_sim_time_bool = _as_bool(use_sim_time_str)

    enable_vis = _as_bool(LaunchConfiguration("enable_vis").perform(context))
    enable_nav = _as_bool(LaunchConfiguration("enable_nav").perform(context))
    enable_rviz = _as_bool(LaunchConfiguration("rviz").perform(context))

    robot_ip = LaunchConfiguration("robot_ip").perform(context).strip()
    rx_port = LaunchConfiguration("rx_port").perform(context).strip()
    tx_port = LaunchConfiguration("tx_port").perform(context).strip()
    odom_vx_scale = LaunchConfiguration("odom_vx_scale").perform(context).strip()
    odom_vy_scale = LaunchConfiguration("odom_vy_scale").perform(context).strip()
    speckle_filter_jump_m = LaunchConfiguration("speckle_filter_jump_m").perform(context).strip()

    allow_crab_arg = LaunchConfiguration("allow_crab").perform(context).strip()
    wait_for_goal_arg = LaunchConfiguration("wait_for_goal").perform(context).strip()
    waypoints_file_arg = LaunchConfiguration("waypoints_file").perform(context).strip()
    patrol_loop_arg = LaunchConfiguration("patrol_loop").perform(context).strip()

    actions = []

    # 1. Binary UDP Wi-Fi bridge (System Python3 so ROS 2 Jazzy rclpy is always used)
    actions.append(
        ExecuteProcess(
            cmd=[
                "/usr/bin/python3",
                str(bridge_script),
                "--ros-args",
                "-p", f"robot_ip:={robot_ip}",
                "-p", f"rx_port:={rx_port}",
                "-p", f"tx_port:={tx_port}",
                "-p", f"odom_vx_scale:={odom_vx_scale}",
                "-p", f"odom_vy_scale:={odom_vy_scale}",
                "-p", f"speckle_filter_jump_m:={speckle_filter_jump_m}",
                "-p", "publish_lidar_tf:=false",
                "-p", f"use_sim_time:={str(use_sim_time_bool).lower()}",
            ],
            output="screen",
        )
    )

    # 2. Static base_link -> sim_lidar TF matching physical URDF & Isaac Sim extrinsics
    actions.append(
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="rospug_base_to_lidar_tf",
            arguments=[
                "--x", "0.0985", "--y", "0.0", "--z", "0.0954",
                "--roll", "0", "--pitch", "0", "--yaw", "0",
                "--frame-id", "base_link", "--child-frame-id", "sim_lidar",
            ],
            parameters=[{"use_sim_time": use_sim_time_bool}],
        )
    )

    # 3. 200 deg LiDAR filter + RViz ray viewer (from installed rospug_sim)
    if enable_vis:
        scan_yaml = str(rospug_share / "config" / "scan_200.yaml")
        actions.append(
            Node(
                package="laser_filters",
                executable="scan_to_scan_filter_chain",
                name="scan_to_scan_filter_chain",
                parameters=[scan_yaml, {"use_sim_time": use_sim_time_bool}],
                remappings=[("scan", "/scan_rplidar"), ("scan_filtered", "/scan_200")],
                output="screen",
            )
        )
        actions.append(
            Node(
                package="rospug_sim",
                executable="visualize_lidar_rays",
                name="lidar_200_ray_viewer",
                parameters=[params_file, {"standalone": False, "use_sim_time": use_sim_time_bool}],
                output="screen",
            )
        )

    # 4. SLAM (mapping) OR AMCL + map_server (localization)
    if enable_slam:
        slam_toolbox_share = Path(get_package_share_directory("slam_toolbox"))
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    str(slam_toolbox_share / "launch" / "online_async_launch.py")
                ),
                launch_arguments={
                    "use_sim_time": str(use_sim_time_bool).lower(),
                    "slam_params_file": slam_params_file,
                }.items(),
            )
        )

    if enable_localization:
        actions.extend(
            [
                Node(
                    package="nav2_map_server",
                    executable="map_server",
                    name="map_server",
                    output="screen",
                    parameters=[
                        amcl_params_file,
                        {
                            "yaml_filename": map_file,
                            "use_sim_time": use_sim_time_bool,
                        },
                    ],
                ),
                Node(
                    package="nav2_amcl",
                    executable="amcl",
                    name="amcl",
                    output="screen",
                    parameters=[
                        amcl_params_file,
                        {"use_sim_time": use_sim_time_bool},
                    ],
                ),
                Node(
                    package="nav2_lifecycle_manager",
                    executable="lifecycle_manager",
                    name="lifecycle_manager_localization",
                    output="screen",
                    parameters=[
                        {
                            "use_sim_time": use_sim_time_bool,
                            "autostart": True,
                            "node_names": ["map_server", "amcl"],
                        }
                    ],
                ),
            ]
        )

    # 5. RViz2
    if enable_rviz:
        if enable_slam:
            rviz_cfg = str(rospug_share / "config" / "slam_2d.rviz")
        elif enable_localization:
            rviz_cfg = str(rospug_share / "config" / "localization_2d.rviz")
        else:
            rviz_cfg = str(rospug_share / "config" / "scan_200.rviz")
        actions.append(
            Node(
                package="rviz2",
                executable="rviz2",
                name="rviz2",
                arguments=["-d", rviz_cfg],
                parameters=[{"use_sim_time": use_sim_time_bool}],
                output="screen",
            )
        )

    # 6. High-level Navigation Node (teleop requires foreground TTY)
    if enable_nav:
        if mode_arg == "teleop":
            actions.append(
                LogInfo(
                    msg=(
                        "[hw_offload] mode:=teleop requires an interactive terminal TTY; "
                        f"skipping background navigation_node. Run in another terminal: bash {teleop_script}"
                    )
                )
            )
        else:
            hl_overrides: dict = {
                "mode": mode_arg,
                "use_sim_time": use_sim_time_bool,
            }
            if allow_crab_arg:
                hl_overrides["allow_crab"] = _as_bool(allow_crab_arg)
            if wait_for_goal_arg:
                hl_overrides["wait_for_goal"] = _as_bool(wait_for_goal_arg)
            if waypoints_file_arg:
                hl_overrides["waypoints_file"] = waypoints_file_arg
            if patrol_loop_arg:
                hl_overrides["patrol_loop"] = _as_bool(patrol_loop_arg)

            actions.append(
                Node(
                    package="rospug_sim",
                    executable="navigation_node",
                    name="rospug_navigation_node",
                    parameters=[params_file, hl_overrides],
                    output="screen",
                )
            )

    return actions


def generate_launch_description() -> LaunchDescription:
    laptop_nav_dir = Path(__file__).resolve().parent.parent
    return LaunchDescription(
        [
            DeclareLaunchArgument("mode", default_value="teleop", description="teleop | classical | neural"),
            DeclareLaunchArgument("enable_slam", default_value="true", description="Launch slam_toolbox online_async"),
            DeclareLaunchArgument("enable_localization", default_value="false", description="Launch map_server + AMCL"),
            DeclareLaunchArgument("use_sim_time", default_value="false", description="Must stay false for hardware"),
            DeclareLaunchArgument("robot_ip", default_value="192.168.149.1", description="Jetson Nano IP"),
            DeclareLaunchArgument("rx_port", default_value="55001", description="UDP port for incoming PIMU/PSCN"),
            DeclareLaunchArgument("tx_port", default_value="55002", description="UDP port for outgoing PCMD"),
            DeclareLaunchArgument("odom_vx_scale", default_value="0.85", description="Forward odom calibration factor"),
            DeclareLaunchArgument("odom_vy_scale", default_value="0.80", description="Lateral odom calibration factor"),
            DeclareLaunchArgument(
                "speckle_filter_jump_m",
                default_value="0.25",
                description="Remove isolated flying-pixel spikes > threshold (0.0 disables)",
            ),
            DeclareLaunchArgument(
                "params_file",
                default_value=str(laptop_nav_dir / "config" / "rospug_hw_params.yaml"),
                description="Hardware parameters YAML for navigation_node & ray viewer",
            ),
            DeclareLaunchArgument(
                "slam_params_file",
                default_value=str(laptop_nav_dir / "config" / "slam_toolbox_hw.yaml"),
                description="Hardware parameters YAML for slam_toolbox",
            ),
            DeclareLaunchArgument(
                "amcl_params_file",
                default_value=str(laptop_nav_dir / "config" / "amcl_hw.yaml"),
                description="Hardware parameters YAML for AMCL + map_server",
            ),
            DeclareLaunchArgument(
                "map",
                default_value=str(laptop_nav_dir / "maps" / "room_map.yaml"),
                description="Saved map YAML path for localization mode",
            ),
            DeclareLaunchArgument("enable_vis", default_value="true", description="Launch scan_200 filter & ray viewer"),
            DeclareLaunchArgument("enable_nav", default_value="true", description="Enable navigation_node"),
            DeclareLaunchArgument("rviz", default_value="true", description="Launch RViz2"),
            DeclareLaunchArgument("allow_crab", default_value="", description="Optional bool override for lateral vy"),
            DeclareLaunchArgument("wait_for_goal", default_value="", description="Optional bool override for wait_for_goal"),
            DeclareLaunchArgument("waypoints_file", default_value="", description="Optional waypoints YAML"),
            DeclareLaunchArgument("patrol_loop", default_value="", description="Optional patrol loop bool"),
            OpaqueFunction(function=_launch_setup),
        ]
    )

