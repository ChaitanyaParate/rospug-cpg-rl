#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
pug_highlevel_controller.py -- ROSpug Hierarchical Navigation & Obstacle Avoidance Controller
=============================================================================================
Stage 2: High-Level Autonomous Obstacle Avoidance and Heading Regulation.
Subscribes to stock Oradar MS200 LiDAR (/scan) and onboard IMU (/pug/imu/data),
and computes real-time velocity setpoints [vx, vy, yaw_rate] on /cmd_vel for
the low-level CPG-RL locomotion policy (pug_rl_node.py).

Operating Modes:
  1. "neural" (default): Runs the trained Stage 2B High-Level Navigation Policy ONNX model
     (48-dim obs: 36 LiDAR sectors + goal/heading + IMU roll/pitch/yaw-rate + command history)
     with hard reflex safety protection.
  2. "classical": Stage 2A reactive obstacle avoidance with closed-loop IMU heading regulation.

Usage:
  rosrun pug_bringup pug_highlevel_controller.py _mode:=neural
"""

from __future__ import annotations

import math
import os
import time
import numpy as np
import rospy
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan, Imu

try:
    import onnxruntime as ort
    HAS_ONNX = True
except ImportError:
    HAS_ONNX = False

try:
    import torch
    HAS_TORCH = True
except ImportError:
    HAS_TORCH = False


def wrap_to_pi(angle: float) -> float:
    """Wraps an angle to [-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


def _apply_deadband(value: float, deadband: float) -> float:
    """Zero small commands inside [-deadband, +deadband] with soft shrinkage outside."""
    if deadband <= 0.0:
        return value
    if abs(value) <= deadband:
        return 0.0
    return math.copysign(abs(value) - deadband, value)


class PugHighLevelController:
    def __init__(self):
        rospy.init_node("pug_highlevel_controller", anonymous=False)

        # ── Mode & Model Parameters ───────────────────────────────────────────
        self.mode = rospy.get_param("~mode", "neural")
        highlevel_onnx = os.path.join(
            os.path.dirname(__file__), "exported_high_level_control", "highlevel_nav_policy.onnx"
        )
        fallback_onnx = os.path.join(
            os.path.dirname(__file__), "exported", "highlevel_nav_policy.onnx"
        )
        default_onnx = highlevel_onnx if os.path.isfile(highlevel_onnx) else fallback_onnx
        self.model_path = rospy.get_param("~nav_model_path", default_onnx)
        self.rate_hz = float(rospy.get_param("~rate_hz", 10.0))
        self.neural_hz = float(rospy.get_param("~neural_hz", 4.0))

        # Velocity envelopes (100% parity with Stage 2B RospugNavEnvCfg)
        self.max_vx = float(rospy.get_param("~max_vx", 0.22))
        self.max_vy = float(rospy.get_param("~max_vy", 0.06))
        self.max_yaw_rate = float(rospy.get_param("~max_yaw_rate", 0.35))
        self.cmd_ema_alpha = float(rospy.get_param("~cmd_ema_alpha", 0.65))

        # Navigation Goals & Teleop Setpoints
        self.target_vx = float(rospy.get_param("~target_vx", 0.20))
        self.target_vy = float(rospy.get_param("~target_vy", 0.0))
        self.goal_dist = float(rospy.get_param("~goal_dist", 2.5))  # Default lookahead

        # Safety & Reflex Thresholds
        self.enable_avoidance = bool(rospy.get_param("~enable_avoidance", True))
        self.clearance_dist = float(rospy.get_param("~clearance_dist", 0.65))
        self.stop_dist = float(rospy.get_param("~stop_dist", 0.22))  # Hard reflex stop
        self.lidar_height = float(rospy.get_param("~lidar_height", 0.191))
        self.lidar_max_dist = float(rospy.get_param("~lidar_max_dist", 2.5))
        # Clear-corridor deadband for neural mode: when front & side clearances exceed
        # caution distance, suppress idle lateral crabbing wobble and yaw drift bias.
        self.neural_clear_dist = float(
            rospy.get_param("~neural_clear_dist", self.clearance_dist)
        )
        if self.neural_clear_dist < 0.0:
            raise ValueError("~neural_clear_dist must be >= 0.0")
        self.neural_clear_vy_deadband = float(
            rospy.get_param("~neural_clear_vy_deadband", self.max_vy)
        )
        if self.neural_clear_vy_deadband < 0.0:
            raise ValueError("~neural_clear_vy_deadband must be >= 0.0")
        self.neural_clear_yaw_deadband = float(
            rospy.get_param("~neural_clear_yaw_deadband", 0.25)
        )
        if self.neural_clear_yaw_deadband < 0.0:
            raise ValueError("~neural_clear_yaw_deadband must be >= 0.0")

        # Classical mode PID gains
        self.heading_kp = float(rospy.get_param("~heading_kp", 1.5))
        self.heading_kd = float(rospy.get_param("~heading_kd", 0.15))
        self.enable_heading_lock = bool(rospy.get_param("~enable_heading_lock", True))
        self.sidestep_vy = float(rospy.get_param("~sidestep_vy", 0.06))

        # Topic names
        lidar_topic = rospy.get_param("~lidar_topic", "/scan")
        imu_topic = rospy.get_param("~imu_topic", "/pug/imu/data")
        cmd_vel_topic = rospy.get_param("~cmd_vel_topic", "/cmd_vel")

        # ── State Buffers ─────────────────────────────────────────────────────
        self.current_yaw = 0.0
        self.current_pitch = 0.0
        self.current_roll = 0.0
        self.current_gyro_z = 0.0
        self.target_yaw = None
        self.imu_received = False

        self.latest_scan = None
        self.scan_received = False
        self.scan_stamp = 0.0
        self.imu_stamp = 0.0
        self.sensor_timeout = float(rospy.get_param("~sensor_timeout", 0.5))

        self.current_cmd = np.zeros(3, dtype=np.float32)  # [vx, vy, wz]
        self.prev_cmd = np.zeros(3, dtype=np.float32)
        self.last_neural_eval_time = 0.0
        self.trap_turn_dir = None  # Latched turn direction (+1 or -1) when escaping 3-sided dead-end

        # ── Initialize Neural Inference Session (ONNX Runtime or TorchScript) ─
        self.ort_session = None
        self.jit_model = None
        if self.mode == "neural":
            pt_fallback = self.model_path.replace(".onnx", ".pt")
            if HAS_ONNX and os.path.isfile(self.model_path):
                try:
                    rospy.loginfo(f"[pug_highlevel] Loading ONNX Navigation Policy: {self.model_path}")
                    opts = ort.SessionOptions()
                    opts.intra_op_num_threads = 2
                    opts.inter_op_num_threads = 1
                    opts.execution_mode = ort.ExecutionMode.ORT_SEQUENTIAL
                    opts.graph_optimization_level = ort.GraphOptimizationLevel.ORT_ENABLE_ALL
                    self.ort_session = ort.InferenceSession(
                        self.model_path, sess_options=opts, providers=["CPUExecutionProvider"]
                    )
                    self.ort_input_name = self.ort_session.get_inputs()[0].name
                    rospy.loginfo(
                        f"[pug_highlevel] ONNX model initialized successfully. Input: {self.ort_input_name}"
                    )
                except Exception as e:
                    rospy.logerr(f"[pug_highlevel] Failed to load ONNX model: {e}. Falling back to classical.")
                    self.mode = "classical"
            elif HAS_TORCH and os.path.isfile(pt_fallback):
                try:
                    rospy.loginfo(f"[pug_highlevel] Loading TorchScript Navigation Policy: {pt_fallback}")
                    self.jit_model = torch.jit.load(pt_fallback, map_location="cpu")
                    self.jit_model.eval()
                    rospy.loginfo("[pug_highlevel] TorchScript model initialized successfully.")
                except Exception as e:
                    rospy.logerr(f"[pug_highlevel] Failed to load TorchScript model: {e}. Falling back to classical.")
                    self.mode = "classical"
            else:
                rospy.logwarn(
                    f"[pug_highlevel] Neural policy not found at '{self.model_path}'! "
                    "Falling back to classical reactive mode until model is exported."
                )
                self.mode = "classical"

        # ── ROS I/O ───────────────────────────────────────────────────────────
        self.cmd_pub = rospy.Publisher(cmd_vel_topic, Twist, queue_size=1)
        self.sub_imu = rospy.Subscriber(imu_topic, Imu, self._cb_imu, queue_size=1)
        self.sub_scan = rospy.Subscriber(lidar_topic, LaserScan, self._cb_scan, queue_size=1)

        rospy.loginfo(
            f"[pug_highlevel] Controller ready | Mode: {self.mode.upper()} | Rate: {self.rate_hz} Hz | "
            f"max_vx: {self.max_vx} m/s | max_vy: {self.max_vy} m/s | max_wz: {self.max_yaw_rate} rad/s"
        )

    # ── Callbacks ─────────────────────────────────────────────────────────────

    def _cb_imu(self, msg: Imu):
        q = msg.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        yaw = math.atan2(siny_cosp, cosy_cosp)

        sinr_cosp = 2.0 * (q.w * q.x + q.y * q.z)
        cosr_cosp = 1.0 - 2.0 * (q.x * q.x + q.y * q.y)
        roll = math.atan2(sinr_cosp, cosr_cosp)

        sinp = 2.0 * (q.w * q.y - q.z * q.x)
        pitch = math.copysign(math.pi / 2.0, sinp) if abs(sinp) >= 1.0 else math.asin(sinp)

        self.current_yaw = yaw
        self.current_roll = roll
        self.current_pitch = pitch
        self.current_gyro_z = msg.angular_velocity.z

        if self.target_yaw is None:
            self.target_yaw = yaw
            rospy.loginfo(f"[pug_highlevel] Latched initial heading: {math.degrees(yaw):+.1f}°")

        self.imu_received = True
        self.imu_stamp = time.time()

    def _cb_scan(self, msg: LaserScan):
        self.latest_scan = msg
        self.scan_received = True
        self.scan_stamp = time.time()

    # ── 36-Sector 2D LiDAR Processing (100% Training Parity) ──────────────────

    def _extract_36_sectors(self) -> tuple[np.ndarray, float]:
        """
        Processes Oradar MS200 /scan and pools unoccluded front-lateral FoV [-100 deg, +100 deg]
        into 36 angular sectors (5.55 deg each) using min-pooling, matching Isaac Lab training.
        Returns:
            sectors_36: shape (36,) ranges in meters clamped to [0.12, 3.5]
            min_clearance: global minimum range across active scan
        """
        scan = self.latest_scan
        if scan is None or len(scan.ranges) == 0:
            return np.full(36, self.lidar_max_dist, dtype=np.float32), self.lidar_max_dist

        angles = np.arange(len(scan.ranges)) * scan.angle_increment + scan.angle_min
        ranges = np.array(scan.ranges, dtype=np.float32)

        # Wrap angles to [-pi, pi]
        angles = np.arctan2(np.sin(angles), np.cos(angles))

        # Filter out hardware self-reflections (<0.12m) and rear-occluded body sector (outside [-100°, +100°])
        fov_rad = math.radians(100.0)
        valid = (
            (angles >= -fov_rad)
            & (angles <= fov_rad)
            & (ranges >= 0.12)
            & np.isfinite(ranges)
            & (ranges <= scan.range_max)
        )

        active_angles = angles[valid]
        active_ranges = ranges[valid]

        if len(active_ranges) == 0:
            return np.full(36, self.lidar_max_dist, dtype=np.float32), self.lidar_max_dist

        # Global minimum clearance
        min_clearance = float(np.min(active_ranges))

        # Bin into 36 sectors across [-100°, +100°]
        bin_edges = np.linspace(-fov_rad, fov_rad, 37)
        sectors_36 = np.full(36, self.lidar_max_dist, dtype=np.float32)

        for i in range(36):
            mask = (active_angles >= bin_edges[i]) & (active_angles < bin_edges[i + 1])
            if np.any(mask):
                sectors_36[i] = np.min(active_ranges[mask])

        # Clamp to [0.12, lidar_max_dist]
        sectors_36 = np.clip(sectors_36, 0.12, self.lidar_max_dist)
        return sectors_36, min_clearance

    # ── Step Computations ─────────────────────────────────────────────────────

    def _filter_clear_corridor_cmd(
        self,
        raw_vy: float,
        raw_wz: float,
        d_front: float,
        d_left: float,
        d_right: float,
    ) -> tuple[float, float]:
        """Suppress lateral wobble and yaw drift bias when all clearances exceed caution distance."""
        clear_dist = self.neural_clear_dist
        if d_front > clear_dist and d_left > clear_dist and d_right > clear_dist:
            return (
                _apply_deadband(raw_vy, self.neural_clear_vy_deadband),
                _apply_deadband(raw_wz, self.neural_clear_yaw_deadband),
            )
        return raw_vy, raw_wz

    def _compute_neural_step(self) -> Twist:
        """Evaluates Stage 2B ONNX Navigation Policy (at 4 Hz) and applies hard safety reflexes (at 10 Hz)."""
        sectors_36, min_clr = self._extract_36_sectors()

        # Hard Safety Reflex (evaluated every 10 Hz tick):
        # If an obstacle breaches the 0.22m chassis safety bubble, immediate zero-throttle reflex
        # override and pivot away from the tighter side.
        # Note: sectors_36[0:18] = Right [-100°, 0°], sectors_36[18:36] = Left [0°, +100°]
        if min_clr < self.stop_dist:
            rospy.logwarn_throttle(1.0, f"[SAFETY REFLEX] Obstacle critical! min_clr={min_clr:.2f}m < {self.stop_dist}m")
            right_sum = np.sum(sectors_36[:18])
            left_sum = np.sum(sectors_36[18:])
            pivot_dir = +1.0 if left_sum >= right_sum else -1.0
            cmd = Twist()
            cmd.linear.x = 0.0
            cmd.linear.y = 0.0
            cmd.angular.z = float(pivot_dir * 0.30)
            self.prev_cmd = self.current_cmd.copy()
            self.current_cmd = np.array([cmd.linear.x, cmd.linear.y, cmd.angular.z], dtype=np.float32)
            return cmd

        # Gate neural inference & EMA filter update to exact 4 Hz training cadence (250 ms),
        # while continuing to publish the active command at 10 Hz so /cmd_vel watchdog never times out.
        now = time.time()
        neural_period = 1.0 / max(self.neural_hz, 1.0)
        if (now - self.last_neural_eval_time) < (neural_period - 0.005):
            cmd = Twist()
            cmd.linear.x = float(np.clip(self.current_cmd[0], 0.0, self.max_vx))
            cmd.linear.y = float(np.clip(self.current_cmd[1], -self.max_vy, self.max_vy))
            cmd.angular.z = float(np.clip(self.current_cmd[2], -self.max_yaw_rate, self.max_yaw_rate))
            return cmd
        self.last_neural_eval_time = now

        # Regional clearance features: Front, Left, Right (3)
        # Sectors: Right (0..14), Front (14..22: ~±22 deg), Left (22..36)
        min_right = float(np.min(sectors_36[0:14])) / self.lidar_max_dist
        min_front = float(np.min(sectors_36[14:22])) / self.lidar_max_dist
        min_left = float(np.min(sectors_36[22:36])) / self.lidar_max_dist

        # Build 48-dim observation vector (100% parity with RospugNavEnv._get_observations)
        norm_lidar = sectors_36 / self.lidar_max_dist  # 36
        obs_48 = np.zeros((1, 48), dtype=np.float32)
        obs_48[0, :36] = norm_lidar
        obs_48[0, 36] = min_front
        obs_48[0, 37] = min_left
        obs_48[0, 38] = min_right
        obs_48[0, 39] = self.current_roll
        obs_48[0, 40] = self.current_pitch
        obs_48[0, 41] = self.current_gyro_z
        obs_48[0, 42:45] = self.current_cmd
        obs_48[0, 45:48] = self.prev_cmd

        # Query ONNX Runtime or TorchScript
        try:
            if self.ort_session is not None:
                ort_inputs = {self.ort_input_name: obs_48}
                ort_outs = self.ort_session.run(None, ort_inputs)
                action_logits = ort_outs[0].squeeze()  # (3,)
            else:
                with torch.no_grad():
                    t_in = torch.from_numpy(obs_48)
                    action_logits = self.jit_model(t_in).squeeze().numpy()
        except Exception as e:
            rospy.logerr_throttle(2.0, f"[pug_highlevel] Neural inference error: {e}")
            return Twist()

        # Action mapping (100% parity with RospugNavEnv._pre_physics_step)
        d_front = min_front * self.lidar_max_dist
        d_left = min_left * self.lidar_max_dist
        d_right = min_right * self.lidar_max_dist

        min_vx = 0.12 if d_front >= 0.50 else 0.0
        raw_vx = min_vx + 0.5 * (math.tanh(action_logits[0]) + 1.0) * (self.max_vx - min_vx)
        raw_vy = math.tanh(action_logits[1]) * self.max_vy
        raw_wz = math.tanh(action_logits[2]) * self.max_yaw_rate

        # Suppress idle lateral wobble and yaw drift bias when front & side clearances
        # are all above the caution distance.
        raw_vy, raw_wz = self._filter_clear_corridor_cmd(
            raw_vy, raw_wz, d_front, d_left, d_right
        )

        # Kinematic speed-turn coupling: smoothly reduce forward speed during sharp turns
        turn_ratio = abs(raw_wz) / max(self.max_yaw_rate, 1e-4)
        vx_cap = self.max_vx * (1.0 - 0.45 * turn_ratio)

        # Front-obstacle braking gate: smoothly throttle max forward speed to 0.0 as front clearance
        # drops from 0.65m down to 0.42m, preventing forward walking into 3-sided dead-ends/walls
        front_scale = float(np.clip((d_front - 0.42) / (0.65 - 0.42), 0.0, 1.0))
        front_vx_cap = self.max_vx * front_scale
        eff_vx = min(raw_vx, vx_cap, front_vx_cap)

        # 3-Sided Dead-End Escape Latch: when Front (<0.55m), Left (<0.70m), and Right (<0.70m) are all blocked,
        # latch a decisive turn direction until Front opens (>=0.80m) so the robot never oscillates in place
        if d_front >= 0.80:
            self.trap_turn_dir = None
        elif d_front < 0.55 and d_left < 0.70 and d_right < 0.70:
            if self.trap_turn_dir is None:
                right_sum = float(np.sum(sectors_36[:18]))
                left_sum = float(np.sum(sectors_36[18:]))
                self.trap_turn_dir = +1.0 if left_sum >= right_sum else -1.0
                rospy.loginfo(
                    f"[pug_highlevel] 3-sided block detected (F={d_front:.2f}m, L={d_left:.2f}m, R={d_right:.2f}m) "
                    f"-> Latching {'LEFT (+wz)' if self.trap_turn_dir > 0 else 'RIGHT (-wz)'} escape pivot"
                )
            eff_vx = 0.0
            raw_vy = 0.0
            raw_wz = self.trap_turn_dir * 0.32

        # Exponential Moving Average filter across steps
        alpha = self.cmd_ema_alpha
        new_vx = alpha * eff_vx + (1.0 - alpha) * self.current_cmd[0]
        new_vy = alpha * raw_vy + (1.0 - alpha) * self.current_cmd[1]
        new_wz = alpha * raw_wz + (1.0 - alpha) * self.current_cmd[2]

        self.prev_cmd = self.current_cmd.copy()
        self.current_cmd = np.array([new_vx, new_vy, new_wz], dtype=np.float32)

        cmd = Twist()
        cmd.linear.x = float(np.clip(new_vx, 0.0, self.max_vx))
        cmd.linear.y = float(np.clip(new_vy, -self.max_vy, self.max_vy))
        cmd.angular.z = float(np.clip(new_wz, -self.max_yaw_rate, self.max_yaw_rate))
        return cmd

    def _compute_classical_step(self) -> Twist:
        """Stage 2A classical reactive controller fallback."""
        sectors_36, min_clr = self._extract_36_sectors()

        # Group 36 sectors into 5 semantic zones:
        # C:  14..22 ([-22.2°, +22.2°])
        # FL: 22..29 ([+22.2°, +61.1°])
        # FR: 7..14  ([-61.1°, -22.2°])
        # L:  29..36 ([+61.1°, +100.0°])
        # R:  0..7   ([-100.0°, -61.1°])
        d_c = float(np.min(sectors_36[14:22]))
        d_fl = float(np.min(sectors_36[22:29]))
        d_fr = float(np.min(sectors_36[7:14]))
        d_l = float(np.min(sectors_36[29:]))
        d_r = float(np.min(sectors_36[:7]))

        # Heading regulation PID
        heading_error = wrap_to_pi(self.target_yaw - self.current_yaw)
        yaw_rate_cmd = self.heading_kp * heading_error - self.heading_kd * self.current_gyro_z
        cmd_yaw = float(np.clip(yaw_rate_cmd, -self.max_yaw_rate, self.max_yaw_rate))

        cmd_vx = self.target_vx
        cmd_vy = self.target_vy

        if self.enable_avoidance:
            if d_c < self.stop_dist:
                cmd_vx = 0.0
                cmd_vy = 0.0
                pivot_dir = +1.0 if (d_fl + d_l) >= (d_fr + d_r) else -1.0
                cmd_yaw = pivot_dir * 0.35
                self.target_yaw = self.current_yaw + pivot_dir * math.radians(25.0)
            elif d_c < self.clearance_dist:
                left_open = (d_fl > self.clearance_dist) and (d_l > 0.40)
                right_open = (d_fr > self.clearance_dist) and (d_r > 0.40)
                slow_factor = float(np.clip((d_c - self.stop_dist) / (self.clearance_dist - self.stop_dist), 0.2, 1.0))
                cmd_vx = self.target_vx * slow_factor
                if left_open and not right_open:
                    cmd_vy = +self.sidestep_vy
                elif right_open and not left_open:
                    cmd_vy = -self.sidestep_vy
                else:
                    turn_dir = +1.0 if (d_fl + d_l) >= (d_fr + d_r) else -1.0
                    cmd_yaw = turn_dir * 0.30
                    self.target_yaw = self.current_yaw + turn_dir * math.radians(15.0)

        cmd = Twist()
        cmd.linear.x = float(np.clip(cmd_vx, 0.0, self.max_vx))
        cmd.linear.y = float(np.clip(cmd_vy, -self.max_vy, self.max_vy))
        cmd.angular.z = float(np.clip(cmd_yaw, -self.max_yaw_rate, self.max_yaw_rate))
        return cmd

    def compute_step(self) -> Twist:
        cmd = Twist()
        if not self.imu_received or self.target_yaw is None:
            return cmd

        now = time.time()
        if now - self.imu_stamp > self.sensor_timeout:
            return cmd
        if self.enable_avoidance and (not self.scan_received or now - self.scan_stamp > self.sensor_timeout):
            return cmd

        if self.mode == "neural" and (self.ort_session is not None or self.jit_model is not None):
            return self._compute_neural_step()
        else:
            return self._compute_classical_step()

    def run(self):
        rate = rospy.Rate(self.rate_hz)
        rospy.loginfo(f"[pug_highlevel] Starting control loop at {self.rate_hz} Hz...")
        try:
            while not rospy.is_shutdown():
                cmd = self.compute_step()
                self.cmd_pub.publish(cmd)
                rate.sleep()
        except rospy.ROSInterruptException:
            pass
        finally:
            self.cmd_pub.publish(Twist())
            rospy.loginfo("[pug_highlevel] Controller stopped. Zero velocity published.")


if __name__ == "__main__":
    node = PugHighLevelController()
    node.run()
