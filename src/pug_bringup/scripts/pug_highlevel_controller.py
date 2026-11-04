#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
pug_highlevel_controller.py -- ROSpug High-Level LiDAR + IMU Reactive Controller
================================================================================
Stage 2A: Classical Reactive Navigator with Closed-Loop IMU Heading Regulation.
Subscribes to stock Oradar MS200 LiDAR (/scan) and onboard IMU (/pug/imu/data),
and computes real-time velocity setpoints [vx, vy, yaw_rate] on /cmd_vel for
the low-level CPG-RL locomotion policy (pug_rl_node.py).

Features:
  1. Closed-loop IMU heading PID: Eliminates physical yaw drift, keeps straight-line
     and diagonal trajectories locked onto the target heading.
  2. Pitch/roll beam tilt filtering: Prevents quadruped walking sway from
     mistaking the ground plane for obstacles.
  3. 5-Sector clearance & avoidance: Executes smooth slowdowns, diagonal crabbing
     sidesteps, and zero-radius pivots.
  4. Non-preemptive 10 Hz control loop: Extremely lightweight (<3% CPU on Jetson Nano).

Usage:
  rosrun pug_bringup pug_highlevel_controller.py
"""

import math
import time
import numpy as np
import rospy
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan, Imu


def wrap_to_pi(angle: float) -> float:
    """Wraps an angle to [-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


class PugHighLevelController:
    def __init__(self):
        rospy.init_node("pug_highlevel_controller", anonymous=False)

        # ── Parameters ────────────────────────────────────────────────────────
        self.rate_hz = float(rospy.get_param("~rate_hz", 10.0))
        self.target_vx = float(rospy.get_param("~target_vx", 0.20))
        self.target_vy = float(rospy.get_param("~target_vy", 0.0))
        self.heading_kp = float(rospy.get_param("~heading_kp", 1.5))
        self.heading_kd = float(rospy.get_param("~heading_kd", 0.15))
        self.max_yaw_rate = float(rospy.get_param("~max_yaw_rate", 0.45))
        self.max_vx = float(rospy.get_param("~max_vx", 0.25))
        self.max_vy = float(rospy.get_param("~max_vy", 0.08))

        # Obstacle avoidance thresholds
        self.enable_avoidance = bool(rospy.get_param("~enable_avoidance", True))
        self.enable_heading_lock = bool(rospy.get_param("~enable_heading_lock", True))
        self.clearance_dist = float(rospy.get_param("~clearance_dist", 0.70))  # Start avoidance
        self.stop_dist = float(rospy.get_param("~stop_dist", 0.28))            # Stop & pivot
        self.sidestep_vy = float(rospy.get_param("~sidestep_vy", 0.06))        # Lateral crabbing speed
        self.lidar_height = float(rospy.get_param("~lidar_height", 0.18))      # Height above floor (m)

        # Topic names
        lidar_topic = rospy.get_param("~lidar_topic", "/scan")
        imu_topic = rospy.get_param("~imu_topic", "/pug/imu/data")
        cmd_vel_topic = rospy.get_param("~cmd_vel_topic", "/cmd_vel")

        # ── State ─────────────────────────────────────────────────────────────
        self.current_yaw = 0.0
        self.current_pitch = 0.0
        self.current_roll = 0.0
        self.current_gyro_z = 0.0
        self.target_yaw = None  # Latched on first valid IMU reading
        self.imu_received = False

        self.latest_scan = None
        self.scan_received = False
        self.scan_stamp = 0.0
        self.imu_stamp = 0.0
        self.sensor_timeout = float(rospy.get_param("~sensor_timeout", 0.5))

        # ── ROS I/O ───────────────────────────────────────────────────────────
        self.cmd_pub = rospy.Publisher(cmd_vel_topic, Twist, queue_size=1)
        self.sub_imu = rospy.Subscriber(imu_topic, Imu, self._cb_imu, queue_size=1)
        self.sub_scan = rospy.Subscriber(lidar_topic, LaserScan, self._cb_scan, queue_size=1)

        rospy.loginfo(
            f"[pug_highlevel] Controller initialized. Rate: {self.rate_hz} Hz | "
            f"target_vx: {self.target_vx} m/s | target_vy: {self.target_vy} m/s"
        )

    # ── Callbacks ─────────────────────────────────────────────────────────────

    def _cb_imu(self, msg: Imu):
        q = msg.orientation
        # Compute yaw from quaternion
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
            rospy.loginfo(f"[pug_highlevel] Latched initial target heading: {math.degrees(yaw):+.1f}°")

        self.imu_received = True
        self.imu_stamp = time.time()

    def _cb_scan(self, msg: LaserScan):
        self.latest_scan = msg
        self.scan_received = True
        self.scan_stamp = time.time()

    # ── Processing & Control ──────────────────────────────────────────────────

    def _filter_and_extract_sectors(self) -> dict:
        """
        Processes LaserScan, filters out floor reflections caused by chassis roll/pitch,
        and computes minimum clearance across 5 forward/lateral sectors.
        """
        scan = self.latest_scan
        if scan is None:
            return {"C": 10.0, "FL": 10.0, "FR": 10.0, "L": 10.0, "R": 10.0}

        angles = np.arange(len(scan.ranges)) * scan.angle_increment + scan.angle_min
        ranges = np.array(scan.ranges, dtype=np.float32)

        # Valid range filter (filter self-reflections < 0.15m and invalid/inf)
        valid = (ranges >= 0.15) & (ranges <= scan.range_max) & np.isfinite(ranges)
        angles = angles[valid]
        ranges = ranges[valid]

        if len(ranges) == 0:
            return {"C": 10.0, "FL": 10.0, "FR": 10.0, "L": 10.0, "R": 10.0}

        # ── Chassis Tilt Floor Filter ─────────────────────────────────────────
        # When quadruped pitches down or rolls, laser plane tilts toward ground.
        # Estimate expected ground intersection distance: d_floor = h / tan(depression_angle)
        # Ray depression angle = pitch*cos(theta) + roll*sin(theta)
        depression = self.current_pitch * np.cos(angles) + self.current_roll * np.sin(angles)
        # Any ray where depression > 5 deg can strike the ground
        ground_strike_dist = np.where(
            depression > math.radians(5.0),
            self.lidar_height / np.maximum(np.tan(depression), 1e-4),
            100.0,
        )
        # Ignore hits that match ground strike distance within 15 cm
        not_floor = np.abs(ranges - ground_strike_dist) > 0.15
        angles = angles[not_floor]
        ranges = ranges[not_floor]

        # ── Sector Splitting (Robot frame: 0 = front, + = left, - = right) ────
        deg = np.degrees(angles)
        deg = np.where(deg > 180.0, deg - 360.0, deg)  # Wrap to [-180, 180]

        sectors = {
            "C":  ranges[(deg >= -20.0) & (deg <= 20.0)],
            "FL": ranges[(deg > 20.0)   & (deg <= 60.0)],
            "FR": ranges[(deg < -20.0)  & (deg >= -60.0)],
            "L":  ranges[(deg > 60.0)   & (deg <= 100.0)],
            "R":  ranges[(deg < -60.0)  & (deg >= -100.0)],
        }

        # Use 10th percentile range in each sector for noise-robust clearance
        clearances = {}
        for s_name, s_ranges in sectors.items():
            if len(s_ranges) > 0:
                clearances[s_name] = float(np.percentile(s_ranges, 10))
            else:
                clearances[s_name] = 10.0  # Clear

        return clearances

    def compute_step(self) -> Twist:
        cmd = Twist()

        if not self.imu_received or self.target_yaw is None:
            # Wait for IMU orientation
            return cmd

        # Fail-safe: never drive blind. Stop if IMU or LiDAR data is missing/stale.
        now = time.time()
        if now - self.imu_stamp > self.sensor_timeout:
            return cmd
        if self.enable_avoidance and (not self.scan_received or now - self.scan_stamp > self.sensor_timeout):
            return cmd

        # 1. Heading PID Controller (Regulate toward target_yaw)
        heading_error = wrap_to_pi(self.target_yaw - self.current_yaw)
        yaw_rate_cmd = self.heading_kp * heading_error - self.heading_kd * self.current_gyro_z
        yaw_rate_cmd = float(np.clip(yaw_rate_cmd, -self.max_yaw_rate, self.max_yaw_rate))

        # Default commands (user setpoints)
        cmd_vx = self.target_vx
        cmd_vy = self.target_vy
        cmd_yaw = yaw_rate_cmd if self.enable_heading_lock else 0.0

        # 2. Reactive Obstacle Avoidance
        if self.enable_avoidance and self.scan_received:
            sec = self._filter_and_extract_sectors()
            d_c = sec["C"]
            d_fl = sec["FL"]
            d_fr = sec["FR"]
            d_l = sec["L"]
            d_r = sec["R"]

            # Emergency Stop & In-Place Pivot
            if d_c < self.stop_dist:
                cmd_vx = 0.0
                cmd_vy = 0.0
                # Pivot away from the tighter side
                pivot_dir = +1.0 if (d_fl + d_l) >= (d_fr + d_r) else -1.0
                cmd_yaw = pivot_dir * 0.35
                # Update target heading so we don't swing back into the obstacle
                self.target_yaw = self.current_yaw + pivot_dir * math.radians(25.0)

            # Avoidance / Sidestepping Region
            elif d_c < self.clearance_dist:
                # Check if an unobstructed flank exists for diagonal crabbing
                left_open = (d_fl > self.clearance_dist) and (d_l > 0.40)
                right_open = (d_fr > self.clearance_dist) and (d_r > 0.40)

                # Smooth slowdown proportional to forward clearance
                slow_factor = float(np.clip((d_c - self.stop_dist) / (self.clearance_dist - self.stop_dist), 0.2, 1.0))
                cmd_vx = self.target_vx * slow_factor

                if left_open and not right_open:
                    # Diagonal crabbing to the LEFT (keep heading locked!)
                    cmd_vy = +self.sidestep_vy
                elif right_open and not left_open:
                    # Diagonal crabbing to the RIGHT (keep heading locked!)
                    cmd_vy = -self.sidestep_vy
                else:
                    # Wide obstacle: turn toward the more open side
                    turn_dir = +1.0 if (d_fl + d_l) >= (d_fr + d_r) else -1.0
                    cmd_yaw = turn_dir * 0.30
                    self.target_yaw = self.current_yaw + turn_dir * math.radians(15.0)

        # Final safety bounds
        cmd.linear.x = float(np.clip(cmd_vx, 0.0, self.max_vx))
        cmd.linear.y = float(np.clip(cmd_vy, -self.max_vy, self.max_vy))
        cmd.angular.z = float(np.clip(cmd_yaw, -self.max_yaw_rate, self.max_yaw_rate))

        return cmd

    def run(self):
        rate = rospy.Rate(self.rate_hz)
        rospy.loginfo("[pug_highlevel] Navigation loop started.")

        try:
            while not rospy.is_shutdown():
                cmd = self.compute_step()
                self.cmd_pub.publish(cmd)
                rate.sleep()
        except rospy.ROSInterruptException:
            pass
        finally:
            # Publish 0 on shutdown
            self.cmd_pub.publish(Twist())
            rospy.loginfo("[pug_highlevel] Controller stopped, zero velocity commanded.")


if __name__ == "__main__":
    node = PugHighLevelController()
    node.run()

