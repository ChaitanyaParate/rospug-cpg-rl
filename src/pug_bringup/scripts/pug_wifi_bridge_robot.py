#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
pug_wifi_bridge_robot.py -- Thin ROS 1 Binary UDP Bridge + Stage 2B RL Fallback
================================================================================
Runs on Jetson Nano (ROS 1 Melodic, Python 3.6+ inside rl_venv) and offloads
2D SLAM / localization / global planning to a laptop over Wi-Fi while keeping
only lightweight binary UDP I/O and local Stage 2B safety fallback on-board.

Wire Protocol (little-endian UDP):
  Robot -> Laptop (default port 55001):
    PIMU (56 B):       <4s I d 10f
      magic=b"PIMU", seq, stamp, qx, qy, qz, qw, gx, gy, gz, ax, ay, az
    PSCN (40 + 2*N B): <4s I d 5f H H  +  N * uint16
      magic=b"PSCN", seq, stamp, angle_min, angle_max, angle_inc, range_min,
      range_max, count, flags, ranges_mm[count] (0=invalid, 65535=inf)
  Laptop -> Robot (default port 55002, 20 Hz):
    PCMD (32 B):       <4s I d 3f I
      magic=b"PCMD", seq, stamp, vx, vy, wz, flags (bit 0 = hard E-stop)
"""

import logging
import math
import os
import socket
import struct
import threading
import time
from typing import Optional, Sequence, Tuple

import numpy as np

try:
    import rospy
    from geometry_msgs.msg import Twist
    from sensor_msgs.msg import Imu, LaserScan
    HAS_ROS1 = True
except ImportError:
    rospy = None
    Twist = None
    Imu = None
    LaserScan = None
    HAS_ROS1 = False

try:
    import onnxruntime as ort
    HAS_ONNX = True
except ImportError:
    ort = None
    HAS_ONNX = False


IMU_STRUCT = struct.Struct("<4sId10f")
SCAN_HDR_STRUCT = struct.Struct("<4sId5fHH")
CMD_STRUCT = struct.Struct("<4sId3fI")

MAGIC_IMU = b"PIMU"
MAGIC_SCAN = b"PSCN"
MAGIC_CMD = b"PCMD"

FLAG_ESTOP = 1

_LOGGER = logging.getLogger("pug_wifi_bridge_robot")


def _log_info(msg):
    if HAS_ROS1 and rospy is not None and rospy.core.is_initialized():
        rospy.loginfo(msg)
    else:
        _LOGGER.info(msg)


def _log_warn(msg):
    if HAS_ROS1 and rospy is not None and rospy.core.is_initialized():
        rospy.logwarn(msg)
    else:
        _LOGGER.warning(msg)


def _log_warn_throttle(period_s, msg):
    if HAS_ROS1 and rospy is not None and rospy.core.is_initialized():
        rospy.logwarn_throttle(period_s, msg)
    else:
        _LOGGER.warning(msg)


def _apply_deadband(value, deadband):
    # type: (float, float) -> float
    if deadband <= 0.0:
        return value
    if abs(value) <= deadband:
        return 0.0
    return math.copysign(abs(value) - deadband, value)


def quat_to_rpy(qx, qy, qz, qw):
    # type: (float, float, float, float) -> Tuple[float, float, float]
    """Convert ROS quaternion (x, y, z, w) to (roll, pitch, yaw) radians."""
    sinr_cosp = 2.0 * (qw * qx + qy * qz)
    cosr_cosp = 1.0 - 2.0 * (qx * qx + qy * qy)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = 2.0 * (qw * qy - qz * qx)
    pitch = math.copysign(math.pi / 2.0, sinp) if abs(sinp) >= 1.0 else math.asin(sinp)

    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return roll, pitch, yaw


def pack_imu_packet(seq, stamp, qx, qy, qz, qw, gx, gy, gz, ax, ay, az):
    # type: (int, float, float, float, float, float, float, float, float, float, float, float) -> bytes
    return IMU_STRUCT.pack(
        MAGIC_IMU,
        int(seq) & 0xFFFFFFFF,
        float(stamp),
        float(qx), float(qy), float(qz), float(qw),
        float(gx), float(gy), float(gz),
        float(ax), float(ay), float(az),
    )


def unpack_imu_packet(data):
    # type: (bytes) -> Tuple[int, float, Tuple[float, float, float, float], Tuple[float, float, float], Tuple[float, float, float]]
    if len(data) != IMU_STRUCT.size:
        raise ValueError("Invalid IMU packet length: %d" % len(data))
    magic, seq, stamp, qx, qy, qz, qw, gx, gy, gz, ax, ay, az = IMU_STRUCT.unpack(data)
    if magic != MAGIC_IMU:
        raise ValueError("Invalid IMU magic: %r" % (magic,))
    return seq, stamp, (qx, qy, qz, qw), (gx, gy, gz), (ax, ay, az)


def encode_ranges_mm(ranges, range_min, range_max):
    # type: (Sequence[float], float, float) -> Tuple[int, ...]
    out = []
    r_max = float(range_max)
    r_min = max(0.001, float(range_min))
    for r in ranges:
        rf = float(r)
        if math.isinf(rf):
            out.append(65535)
        elif math.isnan(rf) or rf <= 0.0 or rf < r_min:
            out.append(0)
        elif rf > r_max:
            out.append(65535)
        else:
            mm = int(round(rf * 1000.0))
            if mm < 1:
                mm = 1
            elif mm > 65534:
                mm = 65534
            out.append(mm)
    return tuple(out)


def pack_scan_packet(seq, stamp, angle_min, angle_max, angle_inc, range_min, range_max, ranges, flags=0):
    # type: (int, float, float, float, float, float, float, Sequence[float], int) -> bytes
    ranges_mm = encode_ranges_mm(ranges, range_min, range_max)
    count = len(ranges_mm)
    if count > 65535:
        raise ValueError("Scan ray count exceeds uint16 max: %d" % count)
    hdr = SCAN_HDR_STRUCT.pack(
        MAGIC_SCAN,
        int(seq) & 0xFFFFFFFF,
        float(stamp),
        float(angle_min),
        float(angle_max),
        float(angle_inc),
        float(range_min),
        float(range_max),
        count,
        int(flags) & 0xFFFF,
    )
    if count == 0:
        return hdr
    return hdr + struct.pack("<%dH" % count, *ranges_mm)


def unpack_scan_packet(data):
    if len(data) < SCAN_HDR_STRUCT.size:
        raise ValueError("Scan packet too short: %d" % len(data))
    magic, seq, stamp, a_min, a_max, a_inc, r_min, r_max, count, flags = SCAN_HDR_STRUCT.unpack_from(data, 0)
    if magic != MAGIC_SCAN:
        raise ValueError("Invalid scan magic: %r" % (magic,))
    expected = SCAN_HDR_STRUCT.size + 2 * count
    if len(data) != expected:
        raise ValueError("Scan packet length mismatch: got %d, expected %d" % (len(data), expected))
    ranges_mm = struct.unpack_from("<%dH" % count, data, SCAN_HDR_STRUCT.size) if count > 0 else ()
    return seq, stamp, a_min, a_max, a_inc, r_min, r_max, flags, ranges_mm


def pack_cmd_packet(seq, stamp, vx, vy, wz, flags=0):
    # type: (int, float, float, float, float, int) -> bytes
    return CMD_STRUCT.pack(
        MAGIC_CMD,
        int(seq) & 0xFFFFFFFF,
        float(stamp),
        float(vx),
        float(vy),
        float(wz),
        int(flags) & 0xFFFFFFFF,
    )


def unpack_cmd_packet(data):
    # type: (bytes) -> Tuple[int, float, float, float, float, int]
    if len(data) != CMD_STRUCT.size:
        raise ValueError("Invalid CMD packet length: %d" % len(data))
    magic, seq, stamp, vx, vy, wz, flags = CMD_STRUCT.unpack(data)
    if magic != MAGIC_CMD:
        raise ValueError("Invalid CMD magic: %r" % (magic,))
    return seq, stamp, vx, vy, wz, flags


def extract_36_sectors(ranges, angle_min, angle_increment, range_max, lidar_max_dist=3.5):
    # type: (Sequence[float], float, float, float, float) -> Tuple[np.ndarray, float]
    """
    Min-pool front-lateral FoV [-100 deg, +100 deg] into 36 sectors matching Stage 2B training.
    Returns (sectors_36, min_clearance).
    """
    if ranges is None or len(ranges) == 0:
        return np.full(36, lidar_max_dist, dtype=np.float32), float(lidar_max_dist)

    ranges_arr = np.asarray(ranges, dtype=np.float32)
    angles = np.arange(len(ranges_arr), dtype=np.float32) * float(angle_increment) + float(angle_min)
    angles = np.arctan2(np.sin(angles), np.cos(angles))

    fov_rad = math.radians(100.0)
    valid = (
        (angles >= -fov_rad)
        & (angles <= fov_rad)
        & (ranges_arr >= 0.12)
        & np.isfinite(ranges_arr)
        & (ranges_arr <= float(range_max))
    )

    active_angles = angles[valid]
    active_ranges = ranges_arr[valid]
    if len(active_ranges) == 0:
        return np.full(36, lidar_max_dist, dtype=np.float32), float(lidar_max_dist)

    min_clearance = float(np.min(active_ranges))
    bin_edges = np.linspace(-fov_rad, fov_rad, 37)
    sectors_36 = np.full(36, lidar_max_dist, dtype=np.float32)
    for i in range(36):
        mask = (active_angles >= bin_edges[i]) & (active_angles < bin_edges[i + 1])
        if np.any(mask):
            sectors_36[i] = float(np.min(active_ranges[mask]))

    sectors_36 = np.clip(sectors_36, 0.12, float(lidar_max_dist)).astype(np.float32)
    return sectors_36, min_clearance


def _default_nav_onnx_path():
    # type: () -> str
    script_dir = os.path.dirname(os.path.abspath(__file__))
    primary = os.path.join(script_dir, "exported_high_level_control", "highlevel_nav_policy.onnx")
    fallback = os.path.join(script_dir, "exported", "highlevel_nav_policy.onnx")
    return primary if os.path.isfile(primary) else fallback


class Stage2BLocalAvoidance:
    """
    On-board Stage 2B RL obstacle-avoidance fallback controller (ONNX Runtime + 10/20 Hz critical reflex).
    Observation, action mapping, clear-corridor deadband, speed-turn coupling, and EMA match
    pug_highlevel_controller.py exactly.
    """

    def __init__(
        self,
        model_path="",
        neural_hz=4.0,
        max_vx=0.22,
        max_vy=0.08,
        max_yaw_rate=0.35,
        cmd_ema_alpha=0.78,
        vx_deadband_u=0.10,
        vy_deadband_u=0.18,
        wz_deadband_u=0.15,
        stop_dist=0.22,
        lidar_max_dist=3.5,
        neural_clear_dist=0.65,
        neural_clear_vy_deadband=0.08,
        neural_clear_yaw_deadband=0.25,
    ):
        self.model_path = model_path or _default_nav_onnx_path()
        self.neural_hz = float(neural_hz)
        self.max_vx = float(max_vx)
        self.max_vy = float(max_vy)
        self.max_yaw_rate = float(max_yaw_rate)
        self.cmd_ema_alpha = float(cmd_ema_alpha)
        self.vx_deadband_u = float(vx_deadband_u)
        self.vy_deadband_u = float(vy_deadband_u)
        self.wz_deadband_u = float(wz_deadband_u)
        self.stop_dist = float(stop_dist)
        self.lidar_max_dist = float(lidar_max_dist)
        self.neural_clear_dist = float(neural_clear_dist)
        self.neural_clear_vy_deadband = float(neural_clear_vy_deadband)
        self.neural_clear_yaw_deadband = float(neural_clear_yaw_deadband)

        self.current_cmd = np.zeros(3, dtype=np.float32)
        self.prev_cmd = np.zeros(3, dtype=np.float32)
        self.last_neural_eval_time = 0.0

        self.ort_session = None
        self.ort_input_name = None
        if HAS_ONNX and self.model_path and os.path.isfile(self.model_path):
            try:
                opts = ort.SessionOptions()
                opts.intra_op_num_threads = 2
                opts.inter_op_num_threads = 1
                opts.execution_mode = ort.ExecutionMode.ORT_SEQUENTIAL
                opts.graph_optimization_level = ort.GraphOptimizationLevel.ORT_ENABLE_ALL
                self.ort_session = ort.InferenceSession(
                    self.model_path, sess_options=opts, providers=["CPUExecutionProvider"]
                )
                self.ort_input_name = self.ort_session.get_inputs()[0].name
                _log_info("[wifi_bridge_robot] Stage 2B ONNX fallback loaded: %s" % self.model_path)
            except Exception as exc:
                _log_warn("[wifi_bridge_robot] Failed to load Stage 2B ONNX (%s); using reflex stop/pivot." % exc)
                self.ort_session = None
        else:
            _log_warn(
                "[wifi_bridge_robot] Stage 2B ONNX unavailable (has_onnx=%s, path=%s); using reflex stop/pivot."
                % (HAS_ONNX, self.model_path)
            )

    @property
    def has_onnx(self):
        # type: () -> bool
        return self.ort_session is not None

    def reset(self, seed_cmd=(0.0, 0.0, 0.0)):
        # type: (Tuple[float, float, float]) -> None
        arr = np.array(
            [
                max(0.0, min(self.max_vx, float(seed_cmd[0]))),
                max(-self.max_vy, min(self.max_vy, float(seed_cmd[1]))),
                max(-self.max_yaw_rate, min(self.max_yaw_rate, float(seed_cmd[2]))),
            ],
            dtype=np.float32,
        )
        self.prev_cmd = arr.copy()
        self.current_cmd = arr
        self.last_neural_eval_time = 0.0

    def step(self, sectors_36, min_clr, roll, pitch, gyro_z, now):
        # type: (np.ndarray, float, float, float, float, float) -> Tuple[float, float, float]
        if min_clr < self.stop_dist:
            right_sum = float(np.sum(sectors_36[:18]))
            left_sum = float(np.sum(sectors_36[18:]))
            pivot_dir = 1.0 if left_sum >= right_sum else -1.0
            vx, vy, wz = 0.0, 0.0, float(pivot_dir * 0.30)
            self.prev_cmd = self.current_cmd.copy()
            self.current_cmd = np.array([vx, vy, wz], dtype=np.float32)
            return vx, vy, wz

        if self.ort_session is None:
            # Safe classical fallback when ONNX runtime/file is unavailable
            self.prev_cmd = self.current_cmd.copy()
            self.current_cmd = np.zeros(3, dtype=np.float32)
            return 0.0, 0.0, 0.0

        neural_period = 1.0 / max(self.neural_hz, 1.0)
        if (now - self.last_neural_eval_time) < (neural_period - 0.005):
            return (
                float(np.clip(self.current_cmd[0], 0.0, self.max_vx)),
                float(np.clip(self.current_cmd[1], -self.max_vy, self.max_vy)),
                float(np.clip(self.current_cmd[2], -self.max_yaw_rate, self.max_yaw_rate)),
            )
        self.last_neural_eval_time = float(now)

        min_right = float(np.min(sectors_36[0:14])) / self.lidar_max_dist
        min_front = float(np.min(sectors_36[14:22])) / self.lidar_max_dist
        min_left = float(np.min(sectors_36[22:36])) / self.lidar_max_dist

        obs_48 = np.zeros((1, 48), dtype=np.float32)
        obs_48[0, :36] = sectors_36 / self.lidar_max_dist
        obs_48[0, 36] = min_front
        obs_48[0, 37] = min_left
        obs_48[0, 38] = min_right
        obs_48[0, 39] = float(roll)
        obs_48[0, 40] = float(pitch)
        obs_48[0, 41] = float(gyro_z)
        obs_48[0, 42:45] = self.current_cmd
        obs_48[0, 45:48] = self.prev_cmd

        ort_outs = self.ort_session.run(None, {self.ort_input_name: obs_48})
        action_logits = np.asarray(ort_outs[0], dtype=np.float32).squeeze()

        d_front = min_front * self.lidar_max_dist

        u_vx = 0.5 * (math.tanh(float(action_logits[0])) + 1.0)
        s_vx = max(0.0, min(1.0, (u_vx - self.vx_deadband_u) / (1.0 - self.vx_deadband_u)))

        u_vy = math.tanh(float(action_logits[1]))
        s_vy = (1.0 if u_vy >= 0.0 else -1.0) * max(
            0.0, min(1.0, (abs(u_vy) - self.vy_deadband_u) / (1.0 - self.vy_deadband_u))
        )

        u_wz = math.tanh(float(action_logits[2]))
        s_wz = (1.0 if u_wz >= 0.0 else -1.0) * max(
            0.0, min(1.0, (abs(u_wz) - self.wz_deadband_u) / (1.0 - self.wz_deadband_u))
        )

        raw_vx = s_vx * self.max_vx
        raw_vy = s_vy * self.max_vy
        raw_wz = s_wz * self.max_yaw_rate

        turn_ratio = abs(raw_wz) / max(self.max_yaw_rate, 1e-4)
        vx_cap = self.max_vx * (1.0 - 0.45 * turn_ratio)
        front_scale = max(0.0, min(1.0, (d_front - 0.42) / (0.65 - 0.42)))
        front_vx_cap = self.max_vx * front_scale
        eff_vx = min(raw_vx, vx_cap, front_vx_cap)

        alpha = self.cmd_ema_alpha
        new_vx = alpha * eff_vx + (1.0 - alpha) * float(self.current_cmd[0])
        new_vy = alpha * raw_vy + (1.0 - alpha) * float(self.current_cmd[1])
        new_wz = alpha * raw_wz + (1.0 - alpha) * float(self.current_cmd[2])

        self.prev_cmd = self.current_cmd.copy()
        self.current_cmd = np.array([new_vx, new_vy, new_wz], dtype=np.float32)

        return (
            float(np.clip(new_vx, 0.0, self.max_vx)),
            float(np.clip(new_vy, -self.max_vy, self.max_vy)),
            float(np.clip(new_wz, -self.max_yaw_rate, self.max_yaw_rate)),
        )


class BridgeCommandArbiter:
    """
    Deterministic safety & fallback arbiter for laptop Wi-Fi velocity commands.
    Invariants:
      1. Laptop E-stop flag (flags & 1) ALWAYS yields [0, 0, 0] immediately.
      2. Idle robot never starts walking on its own if Wi-Fi drops.
      3. Active walking + close front obstacle (< local_avoid_trigger_dist) or Wi-Fi drop
         engages Stage 2B RL obstacle avoidance (bounded by fallback_max_duration_s).
    """

    def __init__(
        self,
        avoidance_ctrl,
        cmd_timeout_s=0.4,
        fallback_mode="rl_avoid",
        fallback_max_duration_s=5.0,
        local_avoid_trigger_dist=0.30,
        local_estop_dist=0.20,
        max_vx=0.22,
        max_vy=0.08,
        max_wz=0.45,
    ):
        self.avoidance = avoidance_ctrl
        self.cmd_timeout_s = float(cmd_timeout_s)
        self.fallback_mode = str(fallback_mode).strip().lower()
        if self.fallback_mode not in ("rl_avoid", "stop"):
            raise ValueError("fallback_mode must be 'rl_avoid' or 'stop', got %r" % (fallback_mode,))
        self.fallback_max_duration_s = float(fallback_max_duration_s)
        self.local_avoid_trigger_dist = float(local_avoid_trigger_dist)
        self.local_estop_dist = float(local_estop_dist)
        self.max_vx = float(max_vx)
        self.max_vy = float(max_vy)
        self.max_wz = float(max_wz)

        self.last_laptop_cmd = (0.0, 0.0, 0.0)
        self.last_laptop_flags = 0
        self.last_laptop_seq = -1
        self.last_laptop_rx_time = None  # type: Optional[float]
        self.was_walking_before_loss = False
        self.active_fallback_since = None  # type: Optional[float]
        self.in_local_override = False

    def update_laptop_cmd(self, seq, vx, vy, wz, flags, rx_time):
        # type: (int, float, float, float, int, float) -> None
        if self.last_laptop_seq >= 0 and seq == self.last_laptop_seq:
            return
        self.last_laptop_seq = int(seq)
        self.last_laptop_cmd = (float(vx), float(vy), float(wz))
        self.last_laptop_flags = int(flags)
        self.last_laptop_rx_time = float(rx_time)

    def _clamp_hw_cmd(self, vx, vy, wz):
        # type: (float, float, float) -> Tuple[float, float, float]
        return (
            max(0.0, min(self.max_vx, float(vx))),
            max(-self.max_vy, min(self.max_vy, float(vy))),
            max(-self.max_wz, min(self.max_wz, float(wz))),
        )

    @staticmethod
    def _is_walking(cmd):
        # type: (Tuple[float, float, float]) -> bool
        return abs(cmd[0]) > 0.015 or abs(cmd[1]) > 0.015 or abs(cmd[2]) > 0.03

    def compute_cmd(self, now, sectors_36, min_clr, front_min, roll, pitch, gyro_z, has_scan):
        # type: (float, np.ndarray, float, Optional[float], float, float, float, bool) -> Tuple[Tuple[float, float, float], str]
        if (self.last_laptop_flags & FLAG_ESTOP) != 0:
            self.active_fallback_since = None
            self.in_local_override = False
            self.was_walking_before_loss = False
            self.avoidance.reset((0.0, 0.0, 0.0))
            return (0.0, 0.0, 0.0), "estop"

        link_fresh = (
            self.last_laptop_rx_time is not None
            and (float(now) - self.last_laptop_rx_time) <= self.cmd_timeout_s
        )

        if link_fresh:
            self.active_fallback_since = None
            clamped = self._clamp_hw_cmd(*self.last_laptop_cmd)
            self.was_walking_before_loss = self._is_walking(clamped)

            f_min = (
                float(front_min)
                if front_min is not None
                else float(np.min(sectors_36[14:22]))
            )
            if has_scan and clamped[0] > 0.02:
                if self.fallback_mode == "rl_avoid" and (
                    f_min < self.local_avoid_trigger_dist or min_clr < self.avoidance.stop_dist
                ):
                    if not self.in_local_override:
                        self.avoidance.reset(clamped)
                        self.in_local_override = True
                    return self.avoidance.step(sectors_36, min_clr, roll, pitch, gyro_z, now), "rl_override"

                if self.fallback_mode == "stop" and f_min < self.local_estop_dist:
                    self.in_local_override = False
                    return (0.0, clamped[1], clamped[2]), "local_estop"

            self.in_local_override = False
            self.avoidance.reset(clamped)
            return clamped, "laptop"

        # Wi-Fi link timed out or never received
        self.in_local_override = False
        if not self.was_walking_before_loss or self.fallback_mode != "rl_avoid" or not has_scan:
            self.active_fallback_since = None
            return (0.0, 0.0, 0.0), "timeout_stop"

        if self.active_fallback_since is None:
            self.active_fallback_since = float(now)

        if (float(now) - self.active_fallback_since) > self.fallback_max_duration_s:
            self.was_walking_before_loss = False
            return (0.0, 0.0, 0.0), "fallback_timeout_stop"

        return self.avoidance.step(sectors_36, min_clr, roll, pitch, gyro_z, now), "rl_fallback"


class PugWifiBridgeRobotNode:
    """ROS 1 Melodic UDP bridge running on Jetson Nano."""

    def __init__(self):
        rospy.init_node("pug_wifi_bridge_robot", anonymous=False)

        self.laptop_ip = str(rospy.get_param("~laptop_ip", "192.168.149.98"))
        self.tx_port = int(rospy.get_param("~tx_port", 55001))
        self.rx_port = int(rospy.get_param("~rx_port", 55002))
        self.auto_lock_laptop_ip = bool(rospy.get_param("~auto_lock_laptop_ip", True))
        self.imu_max_hz = float(rospy.get_param("~imu_max_hz", 50.0))
        self.rate_hz = float(rospy.get_param("~rate_hz", 20.0))
        self.sensor_timeout_s = float(rospy.get_param("~sensor_timeout_s", 1.0))
        self.publish_cmd_vel = bool(rospy.get_param("~publish_cmd_vel", True))

        scan_topic = str(rospy.get_param("~scan_topic", "/scan"))
        imu_topic = str(rospy.get_param("~imu_topic", "/pug/imu/data"))
        cmd_vel_topic = str(rospy.get_param("~cmd_vel_topic", "/cmd_vel"))

        avoidance = Stage2BLocalAvoidance(
            model_path=str(rospy.get_param("~nav_model_path", "")),
            neural_hz=float(rospy.get_param("~neural_hz", 4.0)),
            max_vx=float(rospy.get_param("~max_vx", 0.22)),
            max_vy=float(rospy.get_param("~max_vy", 0.08)),
            max_yaw_rate=float(rospy.get_param("~max_yaw_rate", 0.35)),
            cmd_ema_alpha=float(rospy.get_param("~cmd_ema_alpha", 0.78)),
            vx_deadband_u=float(rospy.get_param("~vx_deadband_u", 0.10)),
            vy_deadband_u=float(rospy.get_param("~vy_deadband_u", 0.18)),
            wz_deadband_u=float(rospy.get_param("~wz_deadband_u", 0.15)),
            stop_dist=float(rospy.get_param("~stop_dist", 0.22)),
            lidar_max_dist=float(rospy.get_param("~lidar_max_dist", 3.5)),
            neural_clear_dist=float(rospy.get_param("~neural_clear_dist", 0.65)),
            neural_clear_vy_deadband=float(rospy.get_param("~neural_clear_vy_deadband", 0.08)),
            neural_clear_yaw_deadband=float(rospy.get_param("~neural_clear_yaw_deadband", 0.25)),
        )
        self.arbiter = BridgeCommandArbiter(
            avoidance_ctrl=avoidance,
            cmd_timeout_s=float(rospy.get_param("~cmd_timeout_s", 0.4)),
            fallback_mode=str(rospy.get_param("~fallback_mode", "rl_avoid")),
            fallback_max_duration_s=float(rospy.get_param("~fallback_max_duration_s", 5.0)),
            local_avoid_trigger_dist=float(rospy.get_param("~local_avoid_trigger_dist", 0.30)),
            local_estop_dist=float(rospy.get_param("~local_estop_dist", 0.20)),
            max_vx=float(rospy.get_param("~max_vx", 0.22)),
            max_vy=float(rospy.get_param("~max_vy", 0.08)),
            max_wz=float(rospy.get_param("~max_yaw_rate", 0.45)),
        )

        self._lock = threading.Lock()
        self._laptop_addr = (self.laptop_ip, self.tx_port)
        self._imu_seq = 0
        self._scan_seq = 0
        self._last_imu_tx_time = 0.0
        self._last_imu_rx_time = 0.0
        self._last_scan_rx_time = 0.0
        self._roll = 0.0
        self._pitch = 0.0
        self._gyro_z = 0.0
        self._sectors_36 = np.full(36, avoidance.lidar_max_dist, dtype=np.float32)
        self._min_clr = float(avoidance.lidar_max_dist)
        self._front_min = float(avoidance.lidar_max_dist)
        self._last_mode = None
        self._tx_errors = 0

        self._tx_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._rx_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._rx_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._rx_sock.bind(("0.0.0.0", self.rx_port))
        self._rx_sock.setblocking(False)

        self.cmd_pub = rospy.Publisher(cmd_vel_topic, Twist, queue_size=1)
        self.sub_imu = rospy.Subscriber(imu_topic, Imu, self._cb_imu, queue_size=2)
        self.sub_scan = rospy.Subscriber(scan_topic, LaserScan, self._cb_scan, queue_size=1)

        rospy.loginfo(
            "[wifi_bridge_robot] Ready | tx->%s:%d rx<-0.0.0.0:%d | fallback=%s (onnx=%s) | publish_cmd_vel=%s",
            self.laptop_ip,
            self.tx_port,
            self.rx_port,
            self.arbiter.fallback_mode,
            avoidance.has_onnx,
            self.publish_cmd_vel,
        )

    def _send_udp(self, payload):
        try:
            self._tx_sock.sendto(payload, self._laptop_addr)
        except OSError as exc:
            self._tx_errors += 1
            if self._tx_errors <= 3 or (self._tx_errors % 50) == 0:
                rospy.logwarn_throttle(2.0, "[wifi_bridge_robot] UDP send error to %s: %s", self._laptop_addr, exc)

    def _cb_imu(self, msg):
        now = time.monotonic()
        q = msg.orientation
        w = msg.angular_velocity
        a = msg.linear_acceleration
        roll, pitch, _ = quat_to_rpy(q.x, q.y, q.z, q.w)

        with self._lock:
            self._roll = roll
            self._pitch = pitch
            self._gyro_z = float(w.z)
            self._last_imu_rx_time = now

            min_period = 1.0 / max(self.imu_max_hz, 1.0)
            if (now - self._last_imu_tx_time) < min_period:
                return
            self._last_imu_tx_time = now
            self._imu_seq += 1
            seq = self._imu_seq

        stamp = msg.header.stamp.to_sec() if msg.header.stamp else time.time()
        pkt = pack_imu_packet(
            seq, stamp,
            q.x, q.y, q.z, q.w,
            w.x, w.y, w.z,
            a.x, a.y, a.z,
        )
        self._send_udp(pkt)

    def _cb_scan(self, msg):
        now = time.monotonic()
        sectors_36, min_clr = extract_36_sectors(
            msg.ranges,
            msg.angle_min,
            msg.angle_increment,
            msg.range_max,
            lidar_max_dist=self.arbiter.avoidance.lidar_max_dist,
        )
        front_min = float(np.min(sectors_36[14:22]))

        with self._lock:
            self._sectors_36 = sectors_36
            self._min_clr = min_clr
            self._front_min = front_min
            self._last_scan_rx_time = now
            self._scan_seq += 1
            seq = self._scan_seq

        stamp = msg.header.stamp.to_sec() if msg.header.stamp else time.time()
        pkt = pack_scan_packet(
            seq,
            stamp,
            msg.angle_min,
            msg.angle_max,
            msg.angle_increment,
            msg.range_min,
            msg.range_max,
            msg.ranges,
            flags=0,
        )
        self._send_udp(pkt)

    def _poll_cmd_udp(self, now):
        latest = None
        latest_addr = None
        while True:
            try:
                data, addr = self._rx_sock.recvfrom(256)
            except BlockingIOError:
                break
            except OSError:
                break
            try:
                parsed = unpack_cmd_packet(data)
            except ValueError:
                continue
            if latest is None or parsed[0] > latest[0] or (latest[0] - parsed[0]) > 1000:
                latest = parsed
                latest_addr = addr

        if latest is not None:
            seq, _stamp, vx, vy, wz, flags = latest
            if self.auto_lock_laptop_ip and latest_addr is not None and latest_addr[0] != self._laptop_addr[0]:
                self._laptop_addr = (latest_addr[0], self.tx_port)
                rospy.loginfo("[wifi_bridge_robot] Auto-locked laptop IP to %s:%d", latest_addr[0], self.tx_port)
            self.arbiter.update_laptop_cmd(seq, vx, vy, wz, flags, now)

    def run(self):
        rate = rospy.Rate(self.rate_hz)
        try:
            while not rospy.is_shutdown():
                now = time.monotonic()
                self._poll_cmd_udp(now)

                with self._lock:
                    sectors_36 = self._sectors_36.copy()
                    min_clr = self._min_clr
                    front_min = self._front_min
                    roll = self._roll
                    pitch = self._pitch
                    gyro_z = self._gyro_z
                    has_scan = (self._last_scan_rx_time > 0.0) and ((now - self._last_scan_rx_time) <= self.sensor_timeout_s)

                (vx, vy, wz), mode = self.arbiter.compute_cmd(
                    now, sectors_36, min_clr, front_min, roll, pitch, gyro_z, has_scan
                )
                if mode != self._last_mode:
                    rospy.loginfo(
                        "[wifi_bridge_robot] Mode -> %s (cmd=[%.3f, %.3f, %.3f], front_min=%.2fm)",
                        mode, vx, vy, wz, front_min,
                    )
                    self._last_mode = mode

                if self.publish_cmd_vel:
                    twist = Twist()
                    twist.linear.x = float(vx)
                    twist.linear.y = float(vy)
                    twist.angular.z = float(wz)
                    self.cmd_pub.publish(twist)

                rate.sleep()
        except rospy.ROSInterruptException:
            pass
        finally:
            if self.publish_cmd_vel:
                self.cmd_pub.publish(Twist())
            try:
                self._tx_sock.close()
                self._rx_sock.close()
            except OSError:
                pass
            rospy.loginfo("[wifi_bridge_robot] Stopped cleanly (zero velocity published).")


def main():
    if not HAS_ROS1:
        raise RuntimeError("rospy is not available; run pug_wifi_bridge_robot.py inside ROS 1 environment.")
    node = PugWifiBridgeRobotNode()
    node.run()


if __name__ == "__main__":
    main()

