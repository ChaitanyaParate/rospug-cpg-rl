#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
wifi_bridge_laptop.py -- Laptop ROS 2 Jazzy Binary UDP Bridge for ROSpug Hardware
===================================================================================
Receives PIMU and PSCN binary UDP packets from Jetson Nano (default port 55001),
unwraps Oradar MS200 [0, 2*pi) scans into monotonic [-pi, +pi) scans (/scan_rplidar),
integrates calibrated IMU yaw + scaled velocity dead-reckoning (/odom + odom->base_link TF),
restamps all messages with laptop wall clock, and streams /cmd_vel back as 20 Hz PCMD
packets to Jetson Nano (default port 55002).

Publishes with RELIABLE + VOLATILE QoS to match unmodified rospug_sim/navigation_node.
"""

from __future__ import annotations

import errno
import fcntl
import math
import os
import signal
import socket
import struct
import sys
import tempfile
import time
from typing import Optional, Sequence

try:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    from geometry_msgs.msg import TransformStamped, Twist
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Imu, LaserScan
    from std_msgs.msg import Bool
    from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster
    HAS_ROS2 = True
except ImportError:
    rclpy = None
    Node = object
    HAS_ROS2 = False


IMU_STRUCT = struct.Struct("<4sId10f")
SCAN_HDR_STRUCT = struct.Struct("<4sId5fHH")
CMD_STRUCT = struct.Struct("<4sId3fI")

MAGIC_IMU = b"PIMU"
MAGIC_SCAN = b"PSCN"
MAGIC_CMD = b"PCMD"

FLAG_ESTOP = 1


class BridgeInstanceLockError(RuntimeError):
    """Raised when another wifi_bridge_laptop.py instance already holds rx_port."""


def acquire_instance_lock(rx_port: int, lock_dir: Optional[str] = None) -> tuple[object, str]:
    """Acquire an exclusive non-blocking lock file for rx_port so dual bridges cannot run together."""
    base_dir = lock_dir or tempfile.gettempdir()
    lock_path = os.path.join(base_dir, f"rospug_wifi_bridge_laptop_{int(rx_port)}.lock")
    fp = open(lock_path, "a+", encoding="utf-8")
    try:
        fcntl.flock(fp.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
    except OSError as exc:
        if isinstance(exc, BlockingIOError) or exc.errno in (errno.EAGAIN, errno.EACCES):
            existing_pid = "unknown"
            try:
                fp.seek(0)
                content = fp.read().strip()
                if content:
                    existing_pid = content
            except OSError:
                pass
            fp.close()
            raise BridgeInstanceLockError(
                f"Another wifi_bridge_laptop.py (PID {existing_pid}) is already using rx_port {int(rx_port)}. "
                "Stop the previous SLAM/navigation terminal first."
            ) from exc
        fp.close()
        raise

    fp.seek(0)
    fp.truncate(0)
    fp.write(f"{os.getpid()}\n")
    fp.flush()
    return fp, lock_path


def release_instance_lock(fp: Optional[object]) -> None:
    """Release and close an instance lock file handle without unlinking the shared lock path."""
    if fp is None:
        return
    try:
        fcntl.flock(fp.fileno(), fcntl.LOCK_UN)
    except OSError:
        pass
    try:
        fp.close()
    except OSError:
        pass


def wrap_to_pi(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def quat_to_rpy(qx: float, qy: float, qz: float, qw: float) -> tuple[float, float, float]:
    sinr_cosp = 2.0 * (qw * qx + qy * qz)
    cosr_cosp = 1.0 - 2.0 * (qx * qx + qy * qy)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = 2.0 * (qw * qy - qz * qx)
    pitch = math.copysign(math.pi / 2.0, sinp) if abs(sinp) >= 1.0 else math.asin(sinp)

    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return roll, pitch, yaw


def yaw_to_quat(yaw: float) -> tuple[float, float, float, float]:
    half = 0.5 * float(yaw)
    return 0.0, 0.0, math.sin(half), math.cos(half)


def pack_cmd_packet(seq: int, stamp: float, vx: float, vy: float, wz: float, flags: int = 0) -> bytes:
    return CMD_STRUCT.pack(
        MAGIC_CMD,
        int(seq) & 0xFFFFFFFF,
        float(stamp),
        float(vx),
        float(vy),
        float(wz),
        int(flags) & 0xFFFFFFFF,
    )


def unpack_cmd_packet(data: bytes) -> tuple[int, float, float, float, float, int]:
    if len(data) != CMD_STRUCT.size:
        raise ValueError(f"Invalid CMD packet length: {len(data)}")
    magic, seq, stamp, vx, vy, wz, flags = CMD_STRUCT.unpack(data)
    if magic != MAGIC_CMD:
        raise ValueError(f"Invalid CMD magic: {magic!r}")
    return seq, stamp, vx, vy, wz, flags


def unpack_imu_packet(
    data: bytes,
) -> tuple[int, float, tuple[float, float, float, float], tuple[float, float, float], tuple[float, float, float]]:
    if len(data) != IMU_STRUCT.size:
        raise ValueError(f"Invalid IMU packet length: {len(data)}")
    magic, seq, stamp, qx, qy, qz, qw, gx, gy, gz, ax, ay, az = IMU_STRUCT.unpack(data)
    if magic != MAGIC_IMU:
        raise ValueError(f"Invalid IMU magic: {magic!r}")
    return seq, stamp, (qx, qy, qz, qw), (gx, gy, gz), (ax, ay, az)


def unpack_scan_packet(
    data: bytes,
) -> tuple[int, float, float, float, float, float, float, int, tuple[int, ...]]:
    if len(data) < SCAN_HDR_STRUCT.size:
        raise ValueError(f"Scan packet too short: {len(data)}")
    magic, seq, stamp, a_min, a_max, a_inc, r_min, r_max, count, flags = SCAN_HDR_STRUCT.unpack_from(data, 0)
    if magic != MAGIC_SCAN:
        raise ValueError(f"Invalid scan magic: {magic!r}")
    expected = SCAN_HDR_STRUCT.size + 2 * count
    if len(data) != expected:
        raise ValueError(f"Scan packet length mismatch: got {len(data)}, expected {expected}")
    ranges_mm = struct.unpack_from(f"<{count}H", data, SCAN_HDR_STRUCT.size) if count > 0 else ()
    return seq, stamp, a_min, a_max, a_inc, r_min, r_max, flags, ranges_mm


def filter_laser_speckles(ranges: Sequence[float], max_jump_m: float = 0.25) -> list[float]:
    """
    Suppress true local-extremum MS200 flying-pixel spikes without deleting
    oblique walls (monotonic range ramps) or sparse distant rays flanked by inf.
    Uses a range-scaled threshold so distant rays are not over-pruned.
    """
    n = len(ranges)
    out = list(ranges)
    if n < 3 or max_jump_m <= 0.0:
        return out
    for i in range(1, n - 1):
        r = out[i]
        left = ranges[i - 1]
        right = ranges[i + 1]
        if not (math.isfinite(r) and math.isfinite(left) and math.isfinite(right)):
            continue
        d_left = r - left
        d_right = r - right
        # Only drop strict local extrema (peaks or dips jumping away from BOTH neighbors)
        if (d_left * d_right) > 0.0:
            thresh = max(float(max_jump_m), 0.12 * min(r, left, right))
            if abs(d_left) > thresh and abs(d_right) > thresh:
                out[i] = float("inf")
    return out


def unwrap_scan_to_minus_pi_pi(
    ranges_mm: Sequence[int],
    angle_min: float,
    angle_max: float,
    angle_inc: float,
    range_min: float,
    range_max: float,
    min_valid_range: float = 0.12,
    max_valid_range: float = 12.0,
    speckle_jump_m: float = 0.25,
) -> tuple[float, float, float, float, float, list[float]]:
    """
    Decode quantized uint16 millimeter ranges and unwrap [0, 2*pi) CCW scans (Oradar MS200)
    into strictly monotonic [-pi, +pi) scans centered at 0.0 rad forward.
    Invalid / 0 / masked / out-of-range rays become float('inf').
    """
    eff_r_min = max(float(min_valid_range), float(range_min))
    eff_r_max = min(float(max_valid_range), float(range_max)) if range_max > 0.0 else float(max_valid_range)

    decoded: list[float] = []
    for mm in ranges_mm:
        if mm == 0 or mm == 65535:
            decoded.append(float("inf"))
            continue
        rm = float(mm) * 0.001
        if not math.isfinite(rm) or rm < eff_r_min or rm > eff_r_max:
            decoded.append(float("inf"))
        else:
            decoded.append(rm)

    count = len(decoded)
    out_angle_min = float(angle_min)
    out_angle_max = float(angle_max)
    out_angle_inc = float(angle_inc)

    if count >= 4 and out_angle_inc > 0.0 and out_angle_min >= -0.05 and out_angle_max > (math.pi + 0.1):
        shift = count // 2
        decoded = decoded[shift:] + decoded[:shift]
        out_angle_min = (out_angle_min + shift * out_angle_inc) - 2.0 * math.pi
        while out_angle_min < -math.pi - 1e-6:
            out_angle_min += 2.0 * math.pi
        while out_angle_min >= math.pi - 1e-6:
            out_angle_min -= 2.0 * math.pi
        out_angle_max = out_angle_min + (count - 1) * out_angle_inc

    if speckle_jump_m > 0.0:
        decoded = filter_laser_speckles(decoded, max_jump_m=speckle_jump_m)

    return out_angle_min, out_angle_max, out_angle_inc, eff_r_min, eff_r_max, decoded


class OdomDeadReckoner:
    """
    Integrates calibrated IMU heading + scaled commanded body velocity into 2D odometry.
    Hardware pug_rl_node cannot walk backwards (vx >= 0), so negative vx is clamped to 0.
    Applies stationary ZUPT yaw-drift locking when no velocity is commanded and |gyro_z| < thresh.
    """

    def __init__(self, vx_scale: float = 0.85, vy_scale: float = 0.80, zupt_gyro_thresh: float = 0.035):
        self.vx_scale = float(vx_scale)
        self.vy_scale = float(vy_scale)
        self.zupt_gyro_thresh = float(zupt_gyro_thresh)
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.yaw_zero: Optional[float] = None
        self.prev_raw_yaw: Optional[float] = None
        self.last_time: Optional[float] = None

    def update(
        self,
        qx: float,
        qy: float,
        qz: float,
        qw: float,
        cmd_vx: float,
        cmd_vy: float,
        gyro_z: float,
        now: float,
        cmd_wz: float = 0.0,
    ) -> tuple[float, float, float, float, float, float]:
        _, _, raw_yaw = quat_to_rpy(qx, qy, qz, qw)
        if self.yaw_zero is None or self.prev_raw_yaw is None:
            self.yaw_zero = raw_yaw
            self.prev_raw_yaw = raw_yaw
        elif (
            abs(float(cmd_vx)) < 0.005
            and abs(float(cmd_vy)) < 0.005
            and abs(float(cmd_wz)) < 0.01
            and abs(float(gyro_z)) < self.zupt_gyro_thresh
        ):
            # Absorb slow IMU bias drift while the robot is standing still.
            self.yaw_zero = wrap_to_pi(self.yaw_zero + wrap_to_pi(raw_yaw - self.prev_raw_yaw))

        self.prev_raw_yaw = raw_yaw
        yaw_odom = wrap_to_pi(raw_yaw - self.yaw_zero)

        vx_eff = max(0.0, float(cmd_vx)) * self.vx_scale
        vy_eff = float(cmd_vy) * self.vy_scale
        out_gyro_z = 0.0 if (
            abs(float(cmd_vx)) < 0.005
            and abs(float(cmd_vy)) < 0.005
            and abs(float(cmd_wz)) < 0.01
            and abs(float(gyro_z)) < self.zupt_gyro_thresh
        ) else float(gyro_z)

        if self.last_time is not None:
            dt = float(now) - self.last_time
            if 0.0 < dt <= 0.5:
                mid_yaw = wrap_to_pi(self.yaw + 0.5 * wrap_to_pi(yaw_odom - self.yaw))
                c = math.cos(mid_yaw)
                s = math.sin(mid_yaw)
                self.x += (vx_eff * c - vy_eff * s) * dt
                self.y += (vx_eff * s + vy_eff * c) * dt

        self.yaw = yaw_odom
        self.last_time = float(now)
        return self.x, self.y, self.yaw, vx_eff, vy_eff, out_gyro_z


if HAS_ROS2:

    class WifiBridgeLaptopNode(Node):
        """ROS 2 Jazzy UDP bridge node connecting laptop SLAM/Nav stack to Jetson Nano."""

        def __init__(self):
            super().__init__("wifi_bridge_laptop")

            self.declare_parameter("robot_ip", "192.168.149.1")
            self.declare_parameter("rx_port", 55001)
            self.declare_parameter("tx_port", 55002)
            self.declare_parameter("cmd_tx_hz", 20.0)
            self.declare_parameter("cmd_vel_timeout_s", 0.5)
            self.declare_parameter("odom_vx_scale", 0.85)
            self.declare_parameter("odom_vy_scale", 0.80)
            self.declare_parameter("zupt_gyro_thresh", 0.015)
            self.declare_parameter("lidar_frame", "sim_lidar")
            self.declare_parameter("base_frame", "base_link")
            self.declare_parameter("odom_frame", "odom")
            self.declare_parameter("publish_lidar_tf", True)
            self.declare_parameter("scan_range_min", 0.12)
            self.declare_parameter("scan_range_max", 12.0)
            self.declare_parameter("speckle_filter_jump_m", 0.25)

            self.robot_ip = str(self.get_parameter("robot_ip").value)
            self.rx_port = int(self.get_parameter("rx_port").value)
            self._instance_lock_fp = None
            self._instance_lock_path = ""
            self._instance_lock_fp, self._instance_lock_path = acquire_instance_lock(self.rx_port)
            self.tx_port = int(self.get_parameter("tx_port").value)
            self.cmd_tx_hz = float(self.get_parameter("cmd_tx_hz").value)
            self.cmd_vel_timeout_s = float(self.get_parameter("cmd_vel_timeout_s").value)
            self.lidar_frame = str(self.get_parameter("lidar_frame").value)
            self.base_frame = str(self.get_parameter("base_frame").value)
            self.odom_frame = str(self.get_parameter("odom_frame").value)
            self.publish_lidar_tf = bool(self.get_parameter("publish_lidar_tf").value)
            self.scan_range_min = float(self.get_parameter("scan_range_min").value)
            self.scan_range_max = float(self.get_parameter("scan_range_max").value)
            self.speckle_filter_jump_m = float(self.get_parameter("speckle_filter_jump_m").value)

            self.odom_calc = OdomDeadReckoner(
                vx_scale=float(self.get_parameter("odom_vx_scale").value),
                vy_scale=float(self.get_parameter("odom_vy_scale").value),
                zupt_gyro_thresh=float(self.get_parameter("zupt_gyro_thresh").value),
            )

            reliable_qos = QoSProfile(
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.VOLATILE,
                history=HistoryPolicy.KEEP_LAST,
                depth=10,
            )

            self.scan_pub = self.create_publisher(LaserScan, "/scan_rplidar", reliable_qos)
            self.imu_pub = self.create_publisher(Imu, "/imu", reliable_qos)
            self.odom_pub = self.create_publisher(Odometry, "/odom", reliable_qos)

            self.tf_broadcaster = TransformBroadcaster(self)
            self.static_tf_broadcaster = StaticTransformBroadcaster(self) if self.publish_lidar_tf else None
            if self.publish_lidar_tf:
                self._publish_static_lidar_tf()

            self.cmd_sub = self.create_subscription(Twist, "/cmd_vel", self._cb_cmd_vel, reliable_qos)
            self.estop_sub = self.create_subscription(Bool, "/wifi_bridge/estop", self._cb_estop, 10)

            self._rx_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self._rx_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            self._rx_sock.bind(("0.0.0.0", self.rx_port))
            self._rx_sock.setblocking(False)

            self._tx_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self._robot_addr = (self.robot_ip, self.tx_port)

            self._cmd_vx = 0.0
            self._cmd_vy = 0.0
            self._cmd_wz = 0.0
            self._cmd_rx_mono = 0.0
            self._estop = False
            self._cmd_seq = 0

            self._last_scan_seq = -1
            self._last_imu_seq = -1
            self._scan_count = 0
            self._imu_count = 0
            self._last_sensor_rx_mono = 0.0
            self._last_scan_max_r = 0.0
            self._imu_seen = False
            self._last_status_mono = time.monotonic()

            self._rx_timer = self.create_timer(0.005, self._poll_udp_rx)
            self._tx_timer = self.create_timer(1.0 / max(self.cmd_tx_hz, 1.0), self._send_cmd_tick)
            self._stat_timer = self.create_timer(5.0, self._log_status)

            self.get_logger().info(
                f"[wifi_bridge_laptop] Ready | rx<-0.0.0.0:{self.rx_port} tx->{self.robot_ip}:{self.tx_port} "
                f"| odom_scale=({self.odom_calc.vx_scale:.2f}, {self.odom_calc.vy_scale:.2f}) | RELIABLE QoS"
            )

        def _publish_static_lidar_tf(self):
            t = TransformStamped()
            t.header.stamp = self.get_clock().now().to_msg()
            t.header.frame_id = self.base_frame
            t.child_frame_id = self.lidar_frame
            t.transform.translation.x = 0.0985
            t.transform.translation.y = 0.0
            t.transform.translation.z = 0.0954
            t.transform.rotation.w = 1.0
            self.static_tf_broadcaster.sendTransform(t)

        def _cb_cmd_vel(self, msg: Twist):
            self._cmd_vx = float(msg.linear.x)
            self._cmd_vy = float(msg.linear.y)
            self._cmd_wz = float(msg.angular.z)
            self._cmd_rx_mono = time.monotonic()

        def _cb_estop(self, msg: Bool):
            self._estop = bool(msg.data)
            self.get_logger().warn(f"[wifi_bridge_laptop] E-STOP set to {self._estop}")

        def _active_cmd(self, now_mono: float) -> tuple[float, float, float, int]:
            if self._estop:
                return 0.0, 0.0, 0.0, FLAG_ESTOP
            if self._cmd_rx_mono > 0.0 and (now_mono - self._cmd_rx_mono) <= self.cmd_vel_timeout_s:
                return self._cmd_vx, self._cmd_vy, self._cmd_wz, 0
            return 0.0, 0.0, 0.0, 0

        def _publish_odom_tf_only(self, stamp_msg, x: float, y: float, yaw: float):
            qx, qy, qz, qw = yaw_to_quat(yaw)
            tf_msg = TransformStamped()
            tf_msg.header.stamp = stamp_msg
            tf_msg.header.frame_id = self.odom_frame
            tf_msg.child_frame_id = self.base_frame
            tf_msg.transform.translation.x = float(x)
            tf_msg.transform.translation.y = float(y)
            tf_msg.transform.translation.z = 0.0
            tf_msg.transform.rotation.x = qx
            tf_msg.transform.rotation.y = qy
            tf_msg.transform.rotation.z = qz
            tf_msg.transform.rotation.w = qw
            self.tf_broadcaster.sendTransform(tf_msg)

        def _publish_odom_and_tf(
            self,
            stamp_msg,
            x: float,
            y: float,
            yaw: float,
            vx_eff: float,
            vy_eff: float,
            wz: float,
        ):
            self._publish_odom_tf_only(stamp_msg, x, y, yaw)
            qx, qy, qz, qw = yaw_to_quat(yaw)

            odom = Odometry()
            odom.header.stamp = stamp_msg
            odom.header.frame_id = self.odom_frame
            odom.child_frame_id = self.base_frame
            odom.pose.pose.position.x = float(x)
            odom.pose.pose.position.y = float(y)
            odom.pose.pose.position.z = 0.0
            odom.pose.pose.orientation.x = qx
            odom.pose.pose.orientation.y = qy
            odom.pose.pose.orientation.z = qz
            odom.pose.pose.orientation.w = qw
            odom.twist.twist.linear.x = float(vx_eff)
            odom.twist.twist.linear.y = float(vy_eff)
            odom.twist.twist.angular.z = float(wz)
            self.odom_pub.publish(odom)

        def _handle_imu_packet(self, data: bytes):
            try:
                seq, _stamp, quat, gyro, acc = unpack_imu_packet(data)
            except ValueError:
                return
            if self._last_imu_seq >= 0 and seq == self._last_imu_seq:
                return
            self._last_imu_seq = seq
            self._imu_count += 1
            now_mono = time.monotonic()
            self._last_sensor_rx_mono = now_mono
            self._imu_seen = True

            stamp_msg = self.get_clock().now().to_msg()
            imu_msg = Imu()
            imu_msg.header.stamp = stamp_msg
            imu_msg.header.frame_id = self.base_frame
            imu_msg.orientation.x = quat[0]
            imu_msg.orientation.y = quat[1]
            imu_msg.orientation.z = quat[2]
            imu_msg.orientation.w = quat[3]
            imu_msg.angular_velocity.x = gyro[0]
            imu_msg.angular_velocity.y = gyro[1]
            imu_msg.angular_velocity.z = gyro[2]
            imu_msg.linear_acceleration.x = acc[0]
            imu_msg.linear_acceleration.y = acc[1]
            imu_msg.linear_acceleration.z = acc[2]
            self.imu_pub.publish(imu_msg)

            vx, vy, cmd_wz, _ = self._active_cmd(now_mono)
            x, y, yaw, vx_eff, vy_eff, wz = self.odom_calc.update(
                quat[0], quat[1], quat[2], quat[3], vx, vy, gyro[2], now_mono, cmd_wz=cmd_wz
            )
            self._publish_odom_and_tf(stamp_msg, x, y, yaw, vx_eff, vy_eff, wz)

        def _handle_scan_packet(self, data: bytes):
            try:
                seq, _stamp, a_min, a_max, a_inc, r_min, r_max, _flags, ranges_mm = unpack_scan_packet(data)
            except ValueError:
                return
            if self._last_scan_seq >= 0 and seq == self._last_scan_seq:
                return
            self._last_scan_seq = seq
            self._scan_count += 1
            self._last_sensor_rx_mono = time.monotonic()

            new_a_min, new_a_max, new_a_inc, eff_r_min, eff_r_max, ranges = unwrap_scan_to_minus_pi_pi(
                ranges_mm,
                a_min,
                a_max,
                a_inc,
                r_min,
                r_max,
                min_valid_range=self.scan_range_min,
                max_valid_range=self.scan_range_max,
                speckle_jump_m=self.speckle_filter_jump_m,
            )

            finite_r = [r for r in ranges if math.isfinite(r)]
            self._last_scan_max_r = max(finite_r) if finite_r else 0.0

            stamp_msg = self.get_clock().now().to_msg()
            # Publish matching odom -> base_link TF at exact scan stamp so slam_toolbox MessageFilter never drops scans.
            self._publish_odom_tf_only(stamp_msg, self.odom_calc.x, self.odom_calc.y, self.odom_calc.yaw)

            scan_msg = LaserScan()
            scan_msg.header.stamp = stamp_msg
            scan_msg.header.frame_id = self.lidar_frame
            scan_msg.angle_min = float(new_a_min)
            scan_msg.angle_max = float(new_a_max)
            scan_msg.angle_increment = float(new_a_inc)
            scan_msg.time_increment = 0.0
            scan_msg.scan_time = 0.1
            scan_msg.range_min = float(eff_r_min)
            scan_msg.range_max = float(eff_r_max)
            scan_msg.ranges = ranges
            self.scan_pub.publish(scan_msg)

        def _poll_udp_rx(self):
            for _ in range(64):
                try:
                    data, _addr = self._rx_sock.recvfrom(4096)
                except BlockingIOError:
                    break
                except OSError:
                    break
                if len(data) < 4:
                    continue
                magic = data[:4]
                if magic == MAGIC_IMU:
                    self._handle_imu_packet(data)
                elif magic == MAGIC_SCAN:
                    self._handle_scan_packet(data)

        def _send_cmd_tick(self):
            now_mono = time.monotonic()
            vx, vy, wz, flags = self._active_cmd(now_mono)
            self._cmd_seq += 1
            pkt = pack_cmd_packet(self._cmd_seq, time.time(), vx, vy, wz, flags=flags)
            try:
                self._tx_sock.sendto(pkt, self._robot_addr)
            except OSError:
                pass

            # Keep odom -> base_link TF alive before first IMU arrives so RViz/slam_toolbox never starve.
            if not self._imu_seen:
                stamp_msg = self.get_clock().now().to_msg()
                self._publish_odom_and_tf(stamp_msg, self.odom_calc.x, self.odom_calc.y, self.odom_calc.yaw, 0.0, 0.0, 0.0)

        def _log_status(self):
            now = time.monotonic()
            dt = max(1e-3, now - self._last_status_mono)
            scan_hz = self._scan_count / dt
            imu_hz = self._imu_count / dt
            self._scan_count = 0
            self._imu_count = 0
            self._last_status_mono = now
            link_age = f"{now - self._last_sensor_rx_mono:.2f}s" if self._last_sensor_rx_mono > 0.0 else "no_rx"
            self.get_logger().info(
                f"[wifi_bridge_laptop] scan={scan_hz:.1f}Hz imu={imu_hz:.1f}Hz max_r={self._last_scan_max_r:.2f}m "
                f"age={link_age} odom=({self.odom_calc.x:+.2f}, {self.odom_calc.y:+.2f}, "
                f"{math.degrees(self.odom_calc.yaw):+.1f}deg)"
            )

        def send_zero_burst(self):
            for _ in range(5):
                self._cmd_seq += 1
                pkt = pack_cmd_packet(self._cmd_seq, time.time(), 0.0, 0.0, 0.0, flags=0)
                try:
                    self._tx_sock.sendto(pkt, self._robot_addr)
                except OSError:
                    break
                time.sleep(0.01)

        def close_sockets(self):
            try:
                self._rx_sock.close()
                self._tx_sock.close()
            except OSError:
                pass
            release_instance_lock(self._instance_lock_fp)
            self._instance_lock_fp = None


def main(args=None):
    if not HAS_ROS2:
        raise RuntimeError("rclpy is not available; source ROS 2 Jazzy setup.bash first.")
    rclpy.init(args=args)
    try:
        node = WifiBridgeLaptopNode()
    except BridgeInstanceLockError as exc:
        print(f"[wifi_bridge_laptop] FATAL: {exc}", file=sys.stderr)
        if rclpy.ok():
            rclpy.shutdown()
        sys.exit(1)

    def _handle_sig(_signum, _frame):
        raise KeyboardInterrupt()

    signal.signal(signal.SIGTERM, _handle_sig)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.send_zero_burst()
        node.close_sockets()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main(sys.argv[1:])

