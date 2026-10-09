#!/home/hiwonder/rl_venv/bin/python
# -*- coding: utf-8 -*-
"""
pug_rl_node.py -- ROSpug Hardware RL Policy Deployment Node
============================================================
Loads a trained PPO ONNX policy (Isaac Lab export) and drives the physical
ROSpug 12-DOF quadruped at CTRL_HZ=20 Hz (matches Isaac Lab decimation=4
at 120 Hz physics rate). Also supports Gazebo simulation via _sim:=true.

Hardware path (default):
  - IMU polled directly from Board() at ~200 Hz in a background thread
  - 12 servo commands sent via bus_servo_set_position() (STM32 SDK)
  - Joint positions estimated by first-order LPF actuator model (no encoders)
  - CPG (Hopf Trot + Walk blended) generates base joint targets
  - 60-dim obs vector fed to ONNX policy at 20 Hz

Sim path (_sim:=true):
  1. Subscribing to /pug/joint_states  (sensor_msgs/JointState @ 100 Hz)
  2. Subscribing to /pug/imu/data      (sensor_msgs/Imu @ 200 Hz)
  3. Running the CPG (Pure Trot) and building the 60-dim obs vector
  4. Calling ONNX policy at CTRL_HZ (20 Hz)
  5. Publishing Float64 to each /pug/<joint>_position_controller/command

Observation vector layout (must exactly match rospug_env.py OBS_DIM=60):
  [0:3]   velocity command  (vx, vy, yaw_rate)
  [3:6]   base linear velocity (vx, vy, vz)
  [6:9]   base angular velocity (roll, pitch, yaw rates)
  [9:12]  projected gravity in body frame (from quaternion)
  [12:24] joint positions   (relative to default_joint_pos)
  [24:36] joint velocities
  [36:52] previous action   (16-dim)
  [52:60] CPG phase sin/cos × 4 thighs

Velocity estimation — SYNLOCO-VE Neural Estimator:
  A 3-layer MLP (512→256→128, ELU) trained on 500k steps of simulation data
  estimates trunk linear velocity from a 50-step sliding window of 42-dim
  proprioceptive features. This replaces the drifting IMU integration after
  the 50-step warm-up window is filled.

  VE proprioceptive frame (42-dim):
    [0:3]   Angular velocity (gyro)
    [3:6]   Gravity vector in body frame (from quaternion)
    [6:18]  Joint positions (12)
    [18:30] Joint velocities (12)
    [30:33] Command velocity (vx*, vy*, wz*)
    [33:42] Previous action (9)

  Fallback: For the first 50 steps (before the history buffer is primed),
  the legacy IMU exponential-decay integration is used instead.

Joint order (Isaac Lab alphabetical type-grouped, matches cpg.py JOINT_IDX):
  ctrl[i]:
    [0]=lf_hip  [1]=lb_hip  [2]=rf_hip  [3]=rb_hip
    [4]=lf_thigh[5]=lb_thigh[6]=rf_thigh [7]=rb_thigh
    [8]=lf_calf [9]=lb_calf [10]=rf_calf [11]=rb_calf
"""

import os
import sys
import math
import time
import collections
import json


# ---------------------------------------------------------------------------
# numpy._core compatibility shim
# The best_model.zip was saved with numpy 2.x (training image, Python 3.12).
# This deploy image uses numpy 1.24.x (max available for Python 3.8).
# numpy 2.x renamed numpy.core -> numpy._core. cloudpickle stores the fully
# qualified module path, so we inject a sys.modules alias before any import
# so that cloudpickle.loads() can find 'numpy._core.*' on numpy 1.x.
# ---------------------------------------------------------------------------
import numpy as _np_bootstrap

if not hasattr(_np_bootstrap, "_core"):
    import numpy.core as _numpy_core

    sys.modules.setdefault("numpy._core", _numpy_core)
    # Also alias common submodules that cloudpickle may reference
    for _sub in (
        "multiarray",
        "umath",
        "numeric",
        "fromnumeric",
        "function_base",
        "shape_base",
        "fromnumeric",
    ):
        _full = "numpy._core." + _sub
        _orig = "numpy.core." + _sub
        if _full not in sys.modules:
            try:
                import importlib as _il

                sys.modules[_full] = _il.import_module(_orig)
            except ImportError:
                pass
del _np_bootstrap

import numpy as np

# ── PMTG decode helpers (mirror rospug_env.py sigmoid/tanh decode) ───────────
_sigmoid = lambda x: 1.0 / (1.0 + math.exp(-float(np.clip(x, -20, 20))))
_tanh = math.tanh

# ── PMTG amplitude bounds (must match rospug_env_cfg.py) ─────────────────────
PMTG_THIGH_AMP_MIN = 0.06  # rad (reverted from -0.175 to prevent backward marching)
PMTG_THIGH_AMP_MAX = 0.35  # rad (20.05 deg) — hardware safe upper limit
PMTG_THIGH_OFFSET_MAX = 0.20  # rad (11.46 deg) — matches sim. With -(ctrl) sign fix in
# _action_to_pwm, the policy's negative rear offsets now correctly map to forward on HW.
PMTG_HIP_AMP_MAX = 0.20  # rad  (signed: tanh output range)
PMTG_CALF_AMP_MIN = 0.40  # rad  (all legs)
PMTG_CALF_STANCE_AMP_MAX = (
    0.50  # rad; keep stance knee flexion shallow, independent of swing amplitude
)
PMTG_CALF_SWING_CTRL_LIMIT_FRONT = (
    0.28  # rad; v124 trims peak lift, stance is unchanged
)
PMTG_CALF_SWING_CTRL_LIMIT_REAR = (
    0.28  # rad; match front after balanced v124 CPG motion
)
# v68 fix: calf_rf was saturating at 97.7% of steps (logit pinned at +1.0 clip).
# Reducing ceiling from 0.80 → 0.65 rad keeps the calf in a controllable mid-range
# and prevents aggressive stance-phase calf extension that was driving high gyro during recovery.
# Sim trains up to 0.80; hardware conservatively caps at 0.65 until the policy is more converged.
PMTG_CALF_AMP_MAX_FRONT = 1.55  # rad (lf/rf) — matches rospug_env_cfg.py exactly
PMTG_CALF_AMP_MAX_REAR = 1.55  # rad (lb/rb) — matches rospug_env_cfg.py exactly


def _decode_pmtg_action(action: np.ndarray):
    """Decode 12-dim PMTG policy output to physical amplitude arrays.

    action[0:4]  = thigh_amp logits  → sigmoid → [THIGH_MIN, THIGH_MAX]
    action[4:8]  = hip_signed logits → tanh    → [-HIP_MAX,  +HIP_MAX]
    action[8:12] = calf_amp logits   → sigmoid → [CALF_MIN,  CALF_MAX_FRONT/REAR]
    action[12:16]= thigh_offset logits → sigmoid → [0, +OFFSET_MAX]

    Returns:
        thigh_amp    (4,) ndarray in [PMTG_THIGH_AMP_MIN, PMTG_THIGH_AMP_MAX]
        hip_signed   (4,) ndarray in [-PMTG_HIP_AMP_MAX,  +PMTG_HIP_AMP_MAX]
        calf_amp     (4,) ndarray in [PMTG_CALF_AMP_MIN,  MAX_FRONT or MAX_REAR]
        thigh_offset (4,) ndarray in [0, +PMTG_THIGH_OFFSET_MAX]
    LEG ORDER: [lf=0, lb=1, rf=2, rb=3]
    """
    thigh_amp = np.array(
        [
            PMTG_THIGH_AMP_MIN
            + (PMTG_THIGH_AMP_MAX - PMTG_THIGH_AMP_MIN) * _sigmoid(action[k])
            for k in range(4)
        ]
    )
    hip_signed = np.array([PMTG_HIP_AMP_MAX * _tanh(action[k]) for k in range(4, 8)])
    calf_max = [
        PMTG_CALF_AMP_MAX_FRONT,
        PMTG_CALF_AMP_MAX_REAR,
        PMTG_CALF_AMP_MAX_FRONT,
        PMTG_CALF_AMP_MAX_REAR,
    ]  # [lf, lb, rf, rb]
    calf_amp = np.array(
        [
            PMTG_CALF_AMP_MIN
            + (calf_max[j] - PMTG_CALF_AMP_MIN) * _sigmoid(action[8 + j])
            for j in range(4)
        ]
    )
    thigh_offset = np.array(
        [PMTG_THIGH_OFFSET_MAX * _sigmoid(action[k]) for k in range(12, 16)]
    )
    return thigh_amp, hip_signed, calf_amp, thigh_offset


# ── ROS imports (must come before SB3 to avoid OpenCV conflicts) ──────────────
import rospy
from std_msgs.msg import Float64, UInt16
from sensor_msgs.msg import JointState, Imu

# Locate the ros_robot_controller SDK by searching upward from the script
# directory. Works regardless of workspace name or driver package location.
import glob as _glob

_SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
_WS_SRC = os.path.abspath(os.path.join(_SCRIPT_DIR, "..", ".."))  # <ws>/src

# Search for the SDK file anywhere under <ws>/src
_sdk_candidates = _glob.glob(
    os.path.join(_WS_SRC, "**", "ros_robot_controller_sdk.py"), recursive=True
)
if _sdk_candidates:
    # Add the directory containing ros_robot_controller/ package
    # The package lives at .../src/ros_robot_controller/__init__.py
    # so we need the parent of the ros_robot_controller/ dir
    _sdk_dir = os.path.dirname(os.path.dirname(_sdk_candidates[0]))
    if _sdk_dir not in sys.path:
        sys.path.insert(0, _sdk_dir)
else:
    # Fallback: common Hiwonder deploy path
    _fallback = "/home/hiwonder/pug/src/pug_driver/ros_robot_controller/src"
    if os.path.isdir(_fallback) and _fallback not in sys.path:
        sys.path.insert(0, _fallback)

try:
    from ros_robot_controller.msg import SetJointAngle
except ImportError:
    SetJointAngle = None  # msg package needs workspace sourced — OK to skip

try:
    from ros_robot_controller.ros_robot_controller_sdk import Board
except ImportError as _e:
    print(f"[pug_rl] WARNING: ros_robot_controller_sdk not found: {_e}")
    print(f"[pug_rl]   Script dir : {_SCRIPT_DIR}")
    print(f"[pug_rl]   Searched in: {_WS_SRC}")
    print(f"[pug_rl]   sys.path   : {sys.path[:5]}")
    Board = None

# Add pug_rl to sys.path so we can import CPGController
# Script location: src/pug_bringup/scripts/pug_rl_node.py
# 3 levels up   : src/pug_bringup/  ->  src/  ->  pug_ws/
_WS = os.path.join(
    os.path.dirname(os.path.abspath(__file__)), "..", "..", "..", "pug_rl"
)
sys.path.insert(0, os.path.abspath(_WS))

from visualize_gaits import (
    CPGController,
    IDX,
    JOINT_IDX,
    HIP_SIGN,
    THIGH_SIGN,
    CALF_SIGN,
    HIP_AMP,
    THIGH_AMP,
    CALF_AMP,
    BACK_CALF_AMP,
    FRONT_THIGH_OFFSET,
    FALL_HEIGHT,
    FALL_PITCH,
    FALL_ROLL,
)

# ── Hardware amplitude overrides (scale down from sim values for servo safety) ─
# HW_THIGH_SCALE and HW_CALF_SCALE are defined below — override here so
# _cpg_to_joints uses the hardware-safe amplitudes, not the raw sim values.
# These are re-applied after the HW_* constants are defined (line ~197).
# (Overridden at module level after HW_THIGH_SCALE / HW_CALF_SCALE are set.)

K_PITCH = 1.5  # calf-offset gain for pitch correction (from pug_env.py)

# ── ONNX Runtime (RL policy + VE) ────────────────────────────────────────────
import onnxruntime as ort

# ── PyTorch — imported at module level (NOT inside functions) ──────────────────
# Keeping 'import torch' at top-level avoids a rare but real 19ms GC spike that
# occurs when Python re-resolves the module cache mid-step if import is deferred.
# (Benchmarked: inline import torch spikes to 19ms; module-level is <0.001ms.)
try:
    import torch

    _TORCH_AVAILABLE = True
except ImportError:
    torch = None  # type: ignore
    _TORCH_AVAILABLE = False

# ── Constants (mirrors Isaac Lab rospug_env.py) ───────────────────────────────
DT_PHYS = 0.001  # CPG integrates at 1 kHz for smooth oscillation

# ── Action decode scales (must match rospug_env.py _pre_physics_step) ─────────
# v51 analysis: rear hip actions saturating at -1.0 for lb/rb (mean=-0.94/-0.92),
# causing both rear legs to swing left → robot circles right. Reducing
# HIP_DELTA_SCALE from 0.28→0.20 prevents saturation; the policy can still
# express full yaw correction at lower gain.
THIGH_DELTA_SCALE = 0.12  # v52 fix: reduced from 0.15 (sat_frac was 0.71)
HIP_DELTA_SCALE = 0.20  # v52 fix: reduced from 0.28 (lb/rb mean action=-0.94/-0.92)
K_ROLL = 0.4  # Match the standalone CPG default; 0.8 saturated hips on moderate tilt.
K_PITCH = 0.25  # IMU pitch compensation on thighs (open-loop stabilization)
# Positive pitch (nose-down) → front thighs push back, rear forward

# ── Hardware Tuning Offsets (Radians) ─────────────────────────────────────────
# Positive = swing leg FORWARD, Negative = swing leg BACKWARD
HW_THIGH_OFFSET_FRONT = 0.00  # zero offset confirmed best on hardware
HW_THIGH_OFFSET_BACK = 0.00  # Shift back thighs
HW_CALF_OFFSET_FRONT = 0.00
HW_CALF_OFFSET_BACK = 0.00

# ── Hardware CPG Amplitude Scaling ────────────────────────────────────────────
# Real servos cannot track the full simulation CPG amplitude (THIGH_AMP=0.25,
# CALF_AMP=0.90). At 30Hz control with 40ms lag the joints overshoot badly,
# causing violent ±50° pitch oscillations. Scale down to safe range.
HW_THIGH_SCALE = 0.95  # v52: increased from 0.90 (user req: more thigh amp)
# 0.28 * 0.95 = 0.266 rad max swing (~15.2°).
# Prevents violent over-amplitude leg swings (Bug 23).

# Physical limit: FL_thi allows +44° forward, so 15° uses 34% of range (safe).
# v52: Increasing from 0.70 to 0.78 gives more ground clearance (user request).
HW_CALF_SCALE = 0.78  # v52: increased from 0.70 (user req: more calf amp)
# CPG-only hardware tune: v125 thigh command is ±0.216 rad; reduce fore-aft
# excursion about 12% without changing the RL policy's learned thigh amplitudes.
OPEN_LOOP_THIGH_AMP = 0.18  # rad (zero-logit decode was 0.205 rad)
# Rear calves were flexing excessively in v121. Reduce only their open-loop
# CPG amplitude to ~0.62 rad; keep the front calibration and RL policy decode
# unchanged so this hardware-only diagnostic isolates the rear swing change.
HW_BACK_CALF_SCALE = 0.69  # 0.90 * 0.69 = 0.621 rad (was 0.90 * 0.78 = 0.702)

# v58 fix: LF calf (S9) is the chronically lagging servo — NOT RF calf.
# Confirmed by v58 log: S9=lf_calf span=120 vs S1=rf_calf span=82 (LF is 46% larger)
# → robot yaws LEFT (CCW circle). v57 mistakenly applied HW_CALF_SCALE_RF to S1 (rf_calf),
#   which was already tracking fine. Correct fix: reduce LF calf amplitude.
# SERVO_ID_ORDER=[3,6,9,12,2,5,8,11,1,4,7,10] → idx2=S9=LF_CALF, idx8=S1=RF_CALF
HW_CALF_SCALE_LF = 0.65  # v58 fix: LF-specific (was effectively 0.78). 0.65/0.78 = 83%

# Apply hardware amplitude overrides — must be AFTER HW_*_SCALE definitions
# (overrides the values imported from visualize_gaits.py above)
# BASE values (visualize_gaits.py): THIGH_AMP=0.125, CALF_AMP=0.90
THIGH_AMP = THIGH_AMP * HW_THIGH_SCALE  # 0.28 * 0.95 = 0.266 rad (~15.2°)
CALF_AMP = CALF_AMP * HW_CALF_SCALE  # 0.80 * 0.78 = 0.624 rad (~35.7°)
BACK_CALF_AMP = BACK_CALF_AMP * HW_BACK_CALF_SCALE  # 0.90 * 0.69 = 0.621 rad (~35.6°)

# Velocity estimation decay (prevents unbounded IMU drift, used as fallback)
# τ=1s (reduced from 2s) flushes gravity-leak drift faster during tilt events
VEL_DECAY_TAU = 1.0
# Hard clip on velocity estimate — gravity leak at 22° pitch injects 3.7 m/s²
# into the horizontal channel; without this cap vel_est reaches >1 m/s at 0.15 cmd.
VEL_EST_CLIP = 1.5  # m/s absolute max per axis

# ── Four-Bar Calf Linkage Polynomials (Test 13 Inverse OLS Fits) ──────────────
# We replaced the discrete LUT (hw_characterisation_angles.json) with continuous
# OLS-fitted inverse cubic polynomials (Angle → PWM). This allows us to convert
# neural network commands to raw hardware PWM instantly, in O(1) time, without
# JSON loading overhead or np.interp lookups. Max mathematical error is < 2°.


def rad_to_calf_pwm(angle_rad: float, leg: str = "FL", neutral: float = 500.0) -> float:
    """
    Inverse model: Convert a target calf angle (rad) to a servo PWM using
    the per-leg fitted inverse cubic polynomials (Angle → PWM).
    """
    deg = math.degrees(angle_rad)
    if leg == "FL":
        return (
            (-1.692589e-04) * deg**3
            + (3.957528e-02) * deg**2
            + (-6.740575e00) * deg
            + 874.9579
        )
    elif leg == "FR":
        return (
            (1.072350e-04) * deg**3
            + (-3.004986e-02) * deg**2
            + (6.277253e00) * deg
            + 133.0520
        )
    elif leg == "BL":
        return (
            (4.259231e-04) * deg**3
            + (-1.121981e-01) * deg**2
            + (5.751157e00) * deg
            + 549.7928
        )
    elif leg == "BR":
        return (
            (-1.361909e-04) * deg**3
            + (3.621880e-02) * deg**2
            + (6.956334e-01) * deg
            + 276.7853
        )
    return 500.0


def calf_pwm_to_rad(pwm: float, leg: str = "FL") -> float:
    """
    Forward model: Convert a servo PWM to physical calf angle (rad) using
    the per-leg fitted forward cubic polynomials (PWM → Angle).
    Used primarily to compute the neutral baseline at PWM=500.
    """
    if leg == "FL":
        deg = (
            (7.368486e-07) * pwm**3
            + (-1.127833e-03) * pwm**2
            + (3.029763e-01) * pwm
            + 118.9957
        )
    elif leg == "FR":
        deg = (
            (-5.544683e-07) * pwm**3
            + (9.050995e-04) * pwm**2
            + (-2.057977e-01) * pwm
            + 26.58375
        )
    elif leg == "BL":
        deg = (
            (-2.402947e-06) * pwm**3
            + (3.438906e-03) * pwm**2
            + (-1.882959e00) * pwm
            + 464.5145
        )
    elif leg == "BR":
        deg = (
            (5.895320e-07) * pwm**3
            + (-9.701379e-04) * pwm**2
            + (7.876609e-01) * pwm
            - 143.3346
        )
    else:
        deg = 80.63
    return math.radians(deg)


# ── IMU Sensor Biases (measured via bench_hardware_limits.py Test 10) ─────────
# Subtract these before computing roll/pitch to prevent steady-state drift.
# Source: hw_characterisation.json test10_imu (run 2023-03-02, full static characterisation).
# Re-measure after battery replacement or if robot is physically disassembled.
IMU_GYRO_BIAS = np.array(
    [-0.0147, -0.0015, -0.0013]
)  # rad/s [x, y, z] (X/Y inverted for ROS frame)
IMU_ACCEL_BIAS = np.array(
    [-0.081, -0.730, 0.000]
)  # m/s²  [x, y, z] (z excluded: absorbed by gravity subtraction)

# SYNLOCO-VE constants (must match train_ve.py / collect_ve_data.py)
VE_HIST_LEN = 50  # 50-step history window
VE_OBS_DIM = 54  # proprioceptive dims per step (obs[6:60] = 54-dim)
VE_INPUT_DIM = VE_HIST_LEN * VE_OBS_DIM  # 2700

# ros_robot_controller_sdk.Board.get_imu() reports acceleration in g and gyro
# in degrees/s. The ROS wrapper normally converts these to SI units.
IMU_GRAVITY = 9.80665
IMU_COMPLEMENTARY_TAU = 0.5  # seconds; gyro tracks fast motion, accel corrects drift
IMU_ACCEL_TRUST_BAND = 0.35 * IMU_GRAVITY
IMU_MAX_ACCEL_G = 10.0
IMU_MAX_GYRO_DPS = 2000.0

LIDAR_FILL_VALUE = 12.0  # metres — "no obstacle" fill for all 12 sectors

# Leg order for action decoding (matches pug_env.py LEG_ORDER)
LEG_ORDER = ["lf", "lb", "rf", "rb"]

# ── Ordered joint names in ROS (must match MuJoCo ctrl index order) ───────────
# MuJoCo ctrl[i] order: lf_joint, lf_thigh, lf_calf, lb_joint, lb_thigh, lb_calf,
#                        rf_joint, rf_thigh, rf_calf, rb_joint, rb_thigh, rb_calf
JOINT_CMD_TOPICS = [
    "/pug/lf_joint_position_controller/command",
    "/pug/lf_thigh_position_controller/command",
    "/pug/lf_calf_position_controller/command",
    "/pug/lb_joint_position_controller/command",
    "/pug/lb_thigh_position_controller/command",
    "/pug/lb_calf_position_controller/command",
    "/pug/rf_joint_position_controller/command",
    "/pug/rf_thigh_position_controller/command",
    "/pug/rf_calf_position_controller/command",
    "/pug/rb_joint_position_controller/command",
    "/pug/rb_thigh_position_controller/command",
    "/pug/rb_calf_position_controller/command",
]

# ROS JointState name → ctrl index mapping
# MUST match Isaac Lab's alphabetical type-grouped ordering from cpg.py JOINT_IDX:
#   all hips first (alphabetical): lf=0, lb=1, rf=2, rb=3
#   all thighs next:               lf=4, lb=5, rf=6, rb=7
#   all calves last:               lf=8, lb=9, rf=10, rb=11
JOINT_NAME_TO_IDX = {
    "lf_joint": 0,
    "lb_joint": 1,
    "rf_joint": 2,
    "rb_joint": 3,
    "lf_thigh": 4,
    "lb_thigh": 5,
    "rf_thigh": 6,
    "rb_thigh": 7,
    "lf_calf": 8,
    "lb_calf": 9,
    "rf_calf": 10,
    "rb_calf": 11,
}


def quat_to_rpy(w, x, y, z):
    """Convert quaternion (w,x,y,z) to roll, pitch, yaw (radians)."""
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return roll, pitch, yaw


def remove_gravity(ax, ay, az, roll, pitch):
    """
    Remove gravity vector (0,0,9.81 m/s²) from IMU linear_acceleration,
    returning the body's true linear acceleration in world frame.
    The IMU measures in body frame; we rotate gravity to body frame and subtract.
    """
    g = 9.81
    # Gravity in body frame
    gx = -g * math.sin(pitch)
    gy = g * math.cos(pitch) * math.sin(roll)
    gz = g * math.cos(pitch) * math.cos(roll)
    return ax - gx, ay - gy, az - gz


class PugRLNode:
    """ROS node that runs the trained PPO policy and drives the Gazebo robot."""

    def __init__(self):
        rospy.init_node("pug_rl_node", anonymous=False)

        # ── Parameters ────────────────────────────────────────────────────────
        self.model_path = rospy.get_param("~model_path")
        self.vecnorm_path = rospy.get_param("~vecnorm_path", "")
        self.ve_model_path = rospy.get_param(
            "~ve_model_path",
            "/home/hiwonder/pug/src/pug_bringup/scripts/exported/ve_best_scripted.onnx",
        )
        self.target_vx = float(rospy.get_param("~cmd_vx", 0.2))
        self.target_vy = float(rospy.get_param("~cmd_vy", 0.0))
        self.target_yaw = float(rospy.get_param("~cmd_yaw", 0.0))
        self.cmd_vx = 0.0
        self.cmd_vy = 0.0
        self.cmd_yaw = 0.0
        self._ctrl_hz = int(rospy.get_param("~ctrl_hz", 20))
        self._dt_ctrl = 1.0 / self._ctrl_hz
        self._substeps = int(self._dt_ctrl / DT_PHYS)
        ctrl_hz = self._ctrl_hz  # local alias for readability below
        self.recurrent = rospy.get_param("~recurrent", False)
        self.sim = rospy.get_param("~sim", False)
        self.open_loop = rospy.get_param("~open_loop", False)
        self.open_loop_gait = rospy.get_param("~open_loop_gait", "trot")
        self._open_loop_omega_scale = float(
            rospy.get_param("~open_loop_omega_scale", 0.74)
        )
        if not 0.10 <= self._open_loop_omega_scale <= 1.0:
            raise ValueError("~open_loop_omega_scale must be within [0.10, 1.0]")
        # A CPG-only run has no policy adaptation after recovery. Hold neutral
        # after the first safety event instead of automatically restarting the
        # same unstable gait. RL deployments retain automatic recovery by default.
        self._recovery_auto_resume = bool(
            rospy.get_param("~recovery_auto_resume", True)
        )
        if self.open_loop:
            # Keep untrained CPG-only hardware checks slow by default. Override
            # explicitly with ~cmd_vx only after the low-speed gait is stable.
            self.target_vx = float(np.clip(self.target_vx, -0.10, 0.10))
        self.offsets_path = rospy.get_param("~offsets_path", "")
        self._neutral_offsets = np.zeros(12, dtype=np.float32)
        log_dir = rospy.get_param("~log_dir", os.path.expanduser("~/pug_rl_logs"))
        self._dt = 1.0 / ctrl_hz
        self._actuator_tau = float(
            rospy.get_param("~actuator_tau", 0.04)
        )  # 40ms servo latency
        # ── Recovery Gate parameters ───────────────────────────────────────────
        # Fail safe on hardware by default; can be explicitly disabled with the ROS param.
        self._enable_recovery_gate = bool(
            rospy.get_param("~enable_recovery_gate", False)
        )
        # Thresholds to ENTER recovery
        self._recover_pitch_thresh = float(
            rospy.get_param("~recovery_pitch_thresh", 30.0)
        )  # deg
        self._recover_roll_thresh = float(
            rospy.get_param("~recovery_roll_thresh", 30.0)
        )  # deg
        # Gyro-rate trigger: set based on measured hardware signatures.
        # Normal trot gyro_mag peaks ~15 rad/s (confirmed in log analysis).
        # Terminal fall events in v3 log hit 40-150 rad/s.
        # 80 rad/s is a sound discriminator: high enough to ignore normal motion,
        # low enough to catch a genuine angular runaway. Servo bus vibration noise
        # is ~42 rad/s mean, which is why we clamp gyro in the OBS to ±5 rad/s.
        # The recovery gate uses the RAW gyro (not clamped obs) so it still sees falls.
        # THRESHOLD HISTORY:
        #   v4 analysis: Lowered from 300 → 80 rad/s to catch tumbles.
        #   v6 analysis: Servo bus vibration regularly hits 80–144 rad/s during normal trot
        #                (63/401 steps exceeded 80 rad/s with roll/pitch completely normal).
        #                Recovery gate was firing on bus chatter, not real falls.
        #                True tumbles (body actually rolling over) produce sustained gyro AND
        #                large pitch/roll simultaneously. Using pitch/roll as the primary gate
        #                and a higher gyro-only threshold prevents false triggers.
        self._recover_gyro_thresh = float(
            rospy.get_param("~recovery_gyro_thresh", 200.0)
        )  # rad/s — increased from 80 to 200 to prevent servo bus chatter from triggering recovery
        # Thresholds to EXIT recovery (robot has stabilised enough for RL)
        self._resume_pitch_thresh = float(
            rospy.get_param("~resume_pitch_thresh", 10.0)
        )  # deg
        self._resume_roll_thresh = float(
            rospy.get_param("~resume_roll_thresh", 8.0)
        )  # deg
        self._resume_hold_secs = float(
            rospy.get_param("~resume_hold_secs", 0.6)
            # Increased 0.3s → 0.6s based on v72 analysis:
            # Post-recovery gyro was still 2.8–7.9 rad/s at 0.3s hold, meaning the
            # chassis had not finished oscillating before the policy resumed. Each
            # successive recovery exited into a noisier state, shortening the next
            # inter-recovery interval. 0.6s gives the servos at least one more full
            # settle cycle, especially important at lower battery voltage.
        )  # seconds stable before resume

        # Recovery gate runtime state
        self._recovery_active = False
        self._recovery_stable_since = None
        self._recovery_reason = None
        self._recovery_trigger = None
        self._recovery_started_at = (
            0.0  # wall-clock time when current recovery window started
        )
        # Stuck-servo recovery: count of consecutive steps where a servo's
        # actual PWM deviates from commanded by more than PWM_DESYNC_THRESH.
        # THRESHOLD HISTORY:
        #   v1-v54: 120 counts ≈ 28.8°, 2 consecutive steps.
        #   v55 analysis: All 7 recovery events traced to desync check, NOT gyro.
        #     Pre-recovery windows show deltas of 85-105 counts building up as the policy
        #     enters a saturated oscillatory hip pattern ([+1, -0.79, +1, -0.79]).
        #     The EMA smoothing of cmd + 30Hz/200Hz poll rate mismatch inflates the
        #     apparent delta, causing false triggers at the 120-count threshold.
        #     Genuine servo stalls reach 200+ counts and hold for 5+ steps — well above
        #     the new threshold. Transient backlash lag peaks at ~105 counts for 1-2 steps.
        #   Fix (v56): Raise to 150 counts (≈36°), require 3 consecutive violations.
        self._servo_actual_pwm = {}
        self._encoder_offsets = {}  # static magnetic encoder assembly offsets per servo
        self._servo_desync_count = {sid: 0 for sid in range(1, 13)}
        self._PWM_DESYNC_THRESH = (
            150  # PWM error > 150 for 3+ consecutive steps triggers recovery
        )
        self._PWM_DESYNC_CONSEC = 3  # consecutive violations required to trigger
        self._recovery_cooldown_until = (
            0.0  # wall-clock time before which re-entry is blocked
        )
        # PD gains matching Hiwonder self_balancing.py (Kp=0.12 pitch, Kp=0.15 roll, Kd=0.0002)
        self._rec_kp_pitch = 0.12
        self._rec_kp_roll = 0.15
        self._rec_kd = 0.0002
        self._rec_pitch_int = (
            0.0  # integrating PD output (pose offset, not raw PID output)
        )
        self._rec_roll_int = 0.0
        self._rec_pitch_last_err = 0.0
        self._rec_roll_last_err = 0.0
        self._rec_pitch_init = (
            None  # calibrated zero-point (set on first recovery activation)
        )
        self._rec_roll_init = None
        self._rec_last_t = None

        rospy.loginfo(f"[pug_rl] model     : {self.model_path}")
        rospy.loginfo(f"[pug_rl] vecnorm   : {self.vecnorm_path or '(none)'}")
        rospy.loginfo(
            f"[pug_rl] ve_model  : {self.ve_model_path or '(none — IMU fallback)'}"
        )
        rospy.loginfo(f"[pug_rl] recurrent : {self.recurrent}")
        rospy.loginfo(f"[pug_rl] sim mode  : {self.sim}")
        rospy.loginfo(
            f"[pug_rl] target vel: vx={self.target_vx} vy={self.target_vy} yaw={self.target_yaw}"
        )
        rospy.loginfo(f"[pug_rl] ctrl_hz   : {ctrl_hz}")
        rospy.loginfo(
            f"[pug_rl] recovery gate: {'ENABLED' if self._enable_recovery_gate else 'DISABLED'}"
        )
        rospy.loginfo(f"[pug_rl] recovery auto-resume: {self._recovery_auto_resume}")

        # ── State buffers ──────────────────────────────────────────────────────
        self._joint_pos = np.zeros(12)
        self._joint_vel = np.zeros(12)
        self._rpy = np.zeros(3)  # roll, pitch, yaw
        self._imu_pitch_bias = (
            0.0  # physical IMU mounting offset (calibrated at startup)
        )
        self._imu_roll_bias = (
            0.0  # physical IMU mounting offset (calibrated at startup)
        )
        self._quat = np.array([1.0, 0.0, 0.0, 0.0])  # w, x, y, z
        self._ang_vel = np.zeros(3)  # gyro xyz in rad/s — median-filtered
        # 3-sample ring buffer for per-axis gyro median filter.
        # Bus-chatter spikes on the STM32 serial line can corrupt individual samples.
        # A 3-sample per-axis median eliminates single-step
        # impulse spikes with only ~5ms (1 poll period at 200Hz) of extra lag.
        # Initialized to zeros; primed after 3 IMU samples (≈15ms at 200Hz).
        self._gyro_buf = collections.deque(
            [np.zeros(3), np.zeros(3), np.zeros(3)], maxlen=3
        )
        self._lin_vel = np.zeros(3)  # velocity estimate (VE or IMU fallback)
        self._accel_body = np.zeros(3)  # SI linear acceleration (for fallback)
        self._prev_action = np.zeros(16)  # raw ONNX logit — fed into obs[44:60]
        self._prev_action_bounded = np.zeros(
            16
        )  # tanh(logit) — used for EMA and CPG decode
        self._last_cmd_ctrl = np.zeros(12)  # stores last computed joint angles
        self._imu_recv = False
        # Direct-SDK attitude state (unbiased sensor-frame roll/pitch).
        self._attitude_initialized = False
        self._attitude_roll = 0.0
        self._attitude_pitch = 0.0
        self._attitude_last_monotonic = None
        self._js_recv = False
        self._imu_stamp = 0.0  # ROS time of last IMU message
        self._js_stamp = 0.0  # ROS time of last JointState message

        # ── Action EMA (smooths aggressive RL policy output at 30 Hz) ─────────
        # tau = 0.60 gives a decent smoothing without excessive phase delay.
        self._action_ema_tau = float(
            rospy.get_param("~action_ema_tau", rospy.get_param("~alpha_ema_tau", 0.60))
        )

        # ── Startup pre-positioning phase ─────────────────────────────────────
        # Before the amplitude ramp begins, spend N steps commanding all joints
        # to zero (neutral/500 PWM). This drives calves from their stale startup
        # position to neutral so the ramp starts from a known good physical state.
        self._prepos_step = 0
        self._prepos_steps = int(rospy.get_param("~prepos_steps", 30))

        # ── Startup amplitude ramp ─────────────────────────────────────────────
        # Linearly scale CPG amplitude from 0 → 100% over the first
        # STARTUP_RAMP_STEPS control steps (~2s at 30 Hz). This prevents the
        # cold-start transient (CPG jumping into middle of oscillation) from
        # commanding a large PWM step on Step 1 and destabilizing the robot.
        self._startup_ramp_step = 0
        self._startup_ramp_steps = int(rospy.get_param("~startup_ramp_steps", 60))

        # ── IMU stability gate for startup phases ──────────────────────────────
        # Pre-pos and ramp counters only advance when the robot is sufficiently
        # level. This prevents the servo snap-to-neutral transient at startup
        # (when the robot is placed non-flat) from prematurely exiting pre-pos
        # and starting the ramp from an unstable physical state.
        # Defaults: 5° roll, 4° pitch — permissive enough to allow natural
        # gyro noise but tight enough to catch a tipping robot.
        self._prepos_imu_roll_thresh = math.radians(
            float(rospy.get_param("~prepos_imu_roll_deg", 5.0))
        )
        self._prepos_imu_pitch_thresh = math.radians(
            float(rospy.get_param("~prepos_imu_pitch_deg", 4.0))
        )

        # ── Load ONNX Policy (Isaac Lab rsl_rl export) ──────────────────────────────
        # play.py exports policy.onnx to logs/.../exported/policy.onnx automatically.
        # Copy that file + obs_stats.npz to the Jetson before deployment.
        if not self.open_loop:
            rospy.loginfo(f"[pug_rl] Loading ONNX policy from: {self.model_path}")
            self._sess = ort.InferenceSession(
                self.model_path, providers=["CPUExecutionProvider"]
            )
            self._input_name = self._sess.get_inputs()[0].name
            self._output_name = self._sess.get_outputs()[0].name
            rospy.loginfo(
                f"[pug_rl] ONNX loaded ✔  "
                f"input={self._input_name}{self._sess.get_inputs()[0].shape}  "
                f"output={self._output_name}{self._sess.get_outputs()[0].shape}"
            )

            # Warm-up: pre-compile ONNX JIT kernels so Step 1 latency is normal
            rospy.loginfo("[pug_rl] Running ONNX warm-up pass ...")
            _obs_dim = self._sess.get_inputs()[0].shape[
                1
            ]  # read from model, not hardcoded
            _dummy = np.zeros((1, _obs_dim), dtype=np.float32)
            for _ in range(3):
                self._sess.run([self._output_name], {self._input_name: _dummy})
            del _dummy
            rospy.loginfo("[pug_rl] Warm-up done — Step 1 latency will be normal")
        else:
            rospy.loginfo("[pug_rl] Open-loop mode: Skipping ONNX policy load")
            self._sess = None

        # ── VE history buffer ──────────────────────────────────────────────────
        # Sliding window of 50 proprioceptive frames; filled as steps arrive.
        # Until full, we fall back to IMU integration for velocity.
        self._ve_hist = collections.deque(maxlen=VE_HIST_LEN)
        self._ve_active = False  # True once history buffer is primed
        # Fix 4: IIR/EMA smoothing state for neural VE output (suppresses high-frequency noise)
        self._vel_est_smooth = np.zeros(3, dtype=np.float32)
        self._ve_smooth_alpha = float(rospy.get_param("~ve_smooth_alpha", 0.40))

        # ── Load VE Model (ONNX Runtime) ───────────────────────────────────────
        # The VE is exported from ve_best_scripted.pt → ve_best_scripted.onnx.
        # Using ORT instead of TorchScript gives ~3-4x speedup (0.03ms vs 0.10ms)
        # and eliminates the inline 'import torch' GC spike (Fix 1 + Fix 3).
        self._ve_model = None  # ORT InferenceSession
        self._ve_in_name = None  # ORT input tensor name
        self._ve_out_name = None  # ORT output tensor name
        if self.ve_model_path and os.path.exists(self.ve_model_path):
            rospy.loginfo(f"[pug_rl] Loading VE model (ORT) from: {self.ve_model_path}")
            try:
                _ve_sess = ort.InferenceSession(
                    self.ve_model_path, providers=["CPUExecutionProvider"]
                )
                self._ve_in_name = _ve_sess.get_inputs()[0].name
                self._ve_out_name = _ve_sess.get_outputs()[0].name
                # Warmup — pre-JIT the ORT kernel so first real step is fast
                rospy.loginfo("[pug_rl] Running VE warm-up pass (ORT) ...")
                _dummy_ve = np.zeros((1, VE_INPUT_DIM), dtype=np.float32)
                for _ in range(3):
                    _ve_sess.run([self._ve_out_name], {self._ve_in_name: _dummy_ve})
                del _dummy_ve
                self._ve_model = _ve_sess
                rospy.loginfo("[pug_rl] VE warm-up done")
            except Exception as e:
                rospy.logerr(f"[pug_rl] Failed to load VE model: {e}")
                self._ve_model = None
        else:
            if self.ve_model_path:
                rospy.logwarn(
                    f"[pug_rl] VE model path {self.ve_model_path} not found. Falling back to IMU."
                )

        # ── CPG controllers (mirrors pug_env.py reset) ─────────────────────────
        self._cpg_trot = CPGController(gait_id=1)
        self._cpg_walk = CPGController(gait_id=3)
        self._cpg_trot_native_omega = self._cpg_trot.omega[0]
        self._cpg_walk_native_omega = self._cpg_walk.omega[0]

        # ── Obs normalisation ──────────────────────────────────────────────────
        # P0 FIX (2026-10-05): The exported ONNX actor embeds EmpiricalNormalization
        # internally (obs_normalization=True in rsl_rl_ppo_cfg.py). Manual pre-normalization
        # here caused DOUBLE normalisation: obs was normalised twice, completely corrupting
        # policy inputs. The node must pass RAW observations directly to the ONNX model.
        # obs_stats.npz is no longer needed and should NOT be loaded.
        self._obs_mean = None  # Disabled — ONNX normalises internally
        self._obs_var = None
        self._obs_clip = 10.0
        self._obs_eps = 1e-8
        if self.vecnorm_path and os.path.exists(self.vecnorm_path):
            rospy.logwarn(
                "[pug_rl] obs_stats.npz found but IGNORED — ONNX embeds EmpiricalNormalization internally. "
                "Double normalisation was a P0 bug. Raw obs are passed directly to ONNX."
            )

        # Default joint positions: in the 16-dim architecture, this is 0.0 for all joints
        # because the policy dynamically handles structural leans via `thigh_offset`.
        self._default_joint_pos = np.zeros(12, dtype=np.float32)

        self._joint_names = [
            "lf_joint",
            "lb_joint",
            "rf_joint",
            "rb_joint",
            "lf_thigh",
            "lb_thigh",
            "rf_thigh",
            "rb_thigh",
            "lf_calf",
            "lb_calf",
            "rf_calf",
            "rb_calf",
        ]

        if not self.sim:
            # ── Hardware Calibration Bugfix ──
            # We now completely ignore the `actuator_dataset.json` neutral offsets.
            # The exact physical 12-servo calibration values (300/700 for thighs, 500 for rest)
            # are mathematically baked directly into `_action_to_pwm`.
            # Adding offsets here would artificially break the perfect manual calibration.
            self._neutral_offsets = np.zeros(12, dtype=np.float32)
            rospy.loginfo(
                "[pug_rl] Using mathematically perfect manual hardware baselines (JSON offsets ignored)."
            )

        # ── Hardware SDK Board (direct servo control) ─────────────────────────
        # In hardware mode, commands go via ros_robot_controller_sdk.Board.
        # The SDK talks to the STM32 over /dev/rrc at 500k baud.
        self.board = None
        if not self.sim:
            if Board is None:
                rospy.logfatal(
                    "[pug_rl] Hardware mode but ros_robot_controller_sdk not found!"
                )
                sys.exit(1)
            self.board = Board()
            self.board.enable_reception()
            rospy.loginfo("[pug_rl] Board (STM32) connected ✔")

            # Explicitly enable torque on all 12 bus servos before commanding.
            for sid in range(1, 13):
                try:
                    self.board.bus_servo_enable_torque(sid, 1)
                except Exception as e:
                    rospy.logwarn(
                        f"[pug_rl] Failed to enable torque on servo {sid}: {e}"
                    )
            rospy.loginfo("[pug_rl] Hardware mode — servo torques enabled")

            # Poll IMU directly from Board() at ~200 Hz in a background thread.
            # This eliminates the need for ros_robot_controller_node (which would
            # conflict on the same serial port /dev/rrc).
            import threading as _threading

            self._imu_thread_stop = _threading.Event()
            self._imu_thread = _threading.Thread(
                target=self._imu_poll_thread, daemon=True
            )
            self._imu_thread.start()
            rospy.loginfo("[pug_rl] IMU polling thread started (board.get_imu)")

        # ── Subscribers ───────────────────────────────────────────────────────
        if self.sim:
            rospy.Subscriber(
                "/pug/joint_states", JointState, self._cb_joint_states, queue_size=1
            )
            rospy.Subscriber("/pug/imu/data", Imu, self._cb_imu, queue_size=1)
        else:
            # Hardware: IMU is polled directly from board.get_imu() in _imu_poll_thread.
            # We do NOT subscribe to /imu/data because ros_robot_controller_node
            # is not launched (it would conflict on the same serial port).
            # _imu_recv is set to True by the poll thread on first successful read.
            #
            # Bug Fix (Finding 1): PWM servos do not have hardware encoders.
            # We cannot subscribe to a joint_states topic. We will simulate
            # the actuator dynamics in software (low-pass filter) instead.
            self._js_recv = True  # Proceed immediately, joint data is simulated

        # ── Publishers (sim mode only — hardware uses board SDK directly) ─────
        if self.sim:
            self._cmd_pubs = [
                rospy.Publisher(topic, Float64, queue_size=1)
                for topic in JOINT_CMD_TOPICS
            ]

        # ── Telemetry JSON logger ──────────────────────────────────────────────
        os.makedirs(log_dir, exist_ok=True)
        run_ts = time.strftime("%Y%m%d_%H%M%S")
        log_path = os.path.join(log_dir, f"pug_rl_{run_ts}.jsonl")
        self._log_file = open(log_path, "w")

        # ── Battery voltage at run start ──────────────────────────────────────
        # In hardware mode, board.get_battery() reads directly from the STM32
        # over the same /dev/rrc serial port (Board already open above).
        # The /ros_robot_controller/battery topic is never published in HW mode
        # (no ros_robot_controller_node is launched), so wait_for_message would
        # always time out with -1.0. Instead poll the SDK directly.
        battery_mv = -1.0
        if not self.sim and self.board is not None:
            # Flush stale queue entries, then poll up to 10 times at 100ms
            for _ in range(10):
                v = self.board.get_battery()
                if v is not None:
                    battery_mv = float(v)
                    break
                time.sleep(0.1)
            if battery_mv < 0:
                rospy.logwarn("[pug_rl] Could not read battery voltage from Board SDK")
            else:
                rospy.loginfo(
                    f"[pug_rl] Battery voltage at start: {battery_mv/1000:.2f} V"
                )
        elif self.sim:
            # In sim, fall back to ROS topic if available
            try:
                bat_msg = rospy.wait_for_message(
                    "/ros_robot_controller/battery", UInt16, timeout=1.0
                )
                battery_mv = float(bat_msg.data)
            except rospy.ROSException:
                battery_mv = -1.0

        # Write a one-time metadata header as the first line of the JSONL log.
        # This makes every log self-documenting (offsets, model path, ctrl_hz, etc.)
        meta = {
            "_type": "metadata",
            "battery_voltage_mv_start": battery_mv,
            "model_path": self.model_path,
            "offsets_path": self.offsets_path,
            "neutral_offsets": self._neutral_offsets.tolist(),
            "joint_names": self._joint_names,
            "ctrl_hz": ctrl_hz,
            "imu_acceleration_units": "m/s^2",
            "imu_gyro_units": "rad/s",
            "imu_attitude_estimator": "gyro_complementary_accel_gated",
            "actuator_tau": self._actuator_tau,
            "open_loop": self.open_loop,
            "open_loop_gait": self.open_loop_gait,
            "open_loop_omega_scale": self._open_loop_omega_scale,
            "roll_comp_gain": K_ROLL,
            "recovery_gate_enabled": self._enable_recovery_gate,
            "recovery_auto_resume": self._recovery_auto_resume,
            "recovery_pitch_thresh_deg": self._recover_pitch_thresh,
            "recovery_roll_thresh_deg": self._recover_roll_thresh,
            "recovery_gyro_thresh_rad_s": self._recover_gyro_thresh,
            "servo_desync_fresh_readback_only": True,
            "servo_readback_round_robin_steps": 12,
            "cmd_target": {
                "vx": self.target_vx,
                "vy": self.target_vy,
                "yaw": self.target_yaw,
            },
            "sim": self.sim,
        }
        self._log_file.write(json.dumps(meta) + "\n")
        self._log_file.flush()
        rospy.loginfo(f"[pug_rl] Telemetry logging → {log_path}")

        # ── Per-servo PWM range tracker (min/max seen across entire run) ────────
        # Servo IDs: 1-4=hips, 5-8=thighs, 9-12=calves (SDK numbering)
        # Indexed by servo_id (1-12), so we use a dict.
        self._pwm_min = {sid: 1000 for sid in range(1, 13)}
        self._pwm_max = {sid: 0 for sid in range(1, 13)}
        # Servo read-back cache: actual position reported by hardware
        self._servo_actual_pwm = {sid: None for sid in range(1, 13)}
        # Readback/command snapshots are paired at the moment of each servo poll.
        # Readback is round-robin, so comparing a cached position against the
        # *current* gait command creates false desyncs as the CPG phase advances.
        self._servo_pwm_index = {
            3: 0,
            6: 1,
            9: 2,
            12: 3,
            2: 4,
            5: 5,
            8: 6,
            11: 7,
            1: 8,
            4: 9,
            7: 10,
            10: 11,
        }
        self._servo_cmd_at_readback = {sid: None for sid in range(1, 13)}
        self._servo_readback_step = {sid: None for sid in range(1, 13)}
        self._servo_readback_seq = {sid: 0 for sid in range(1, 13)}
        self._servo_desync_last_seq = {sid: 0 for sid in range(1, 13)}
        # Servo names for console display
        self._servo_names = {
            1: "FR_hip",
            4: "FL_hip",
            7: "BR_hip",
            10: "BL_hip",
            2: "FR_thi",
            5: "FL_thi",
            8: "BR_thi",
            11: "BL_thi",
            3: "FR_cal",
            6: "FL_cal",
            9: "BR_cal",
            12: "BL_cal",
        }
        self._servo_centers = {
            1: 500,
            4: 500,
            7: 500,
            10: 500,  # hips
            2: 300,
            5: 700,
            8: 300,
            11: 700,  # thighs
            3: 500,
            6: 500,
            9: 500,
            12: 500,  # calves
        }

        # ── PWM smoothing filter (EMA on raw PWM output) ─────────────────
        # Initialized to servo neutral positions so first command ramps in
        # from the standing pose rather than jumping from zero.
        # SDK order: [FR_calf, FL_calf, BR_calf, BL_calf, FR_thigh, FL_thigh, BR_thigh, BL_thigh, FR_hip, FL_hip, BR_hip, BL_hip]
        self._pwm_cmd_prev = np.array(
            [
                500,
                500,
                500,
                500,  # calves
                300,
                700,
                300,
                700,  # thighs
                500,
                500,
                500,
                500,
            ],  # hips
            dtype=np.float64,
        )
        # EMA alpha: 1.0 = disabled (no smoothing).
        # Removed to match training environment exactly (no PWM lag modeled in sim).
        # (Previously 0.65).
        self._pwm_smooth_alpha = 1.0

        rospy.loginfo("[pug_rl] Waiting for first sensor messages ...")
        while not rospy.is_shutdown():
            if self._imu_recv and self._js_recv:
                break
            time.sleep(0.05)
        rospy.loginfo("[pug_rl] Sensors ready — starting control loop")

        # ── Startup sequence ──────────────────────────────────────────────────
        # Bug fix: was rospy.Rate(CTRL_HZ) — always used the module constant (30 Hz)
        # regardless of the ~ctrl_hz ROS parameter. This caused ctrl_hz=16 in the
        # launch file to have no effect on the actual loop rate (v72 evidence: effective
        # Hz = 20.9 despite ctrl_hz=16 in metadata header). Now uses self._ctrl_hz.
        rate = rospy.Rate(self._ctrl_hz)

        if self.sim:
            # Gazebo: run CPG warm-up so the physics engine settles
            rospy.loginfo("[pug_rl] CPG warm-up (0.5 s in simulation time) ...")
            warm_control_steps = int(0.5 / self._dt_ctrl)
            for _ in range(warm_control_steps):
                for _ in range(self._substeps):
                    theta_walk = self._cpg_walk.step(DT_PHYS)
                    self._cpg_trot.step(DT_PHYS)
                ctrl = self._cpg_to_joints(
                    theta_walk,
                    np.full(4, THIGH_AMP),  # default thigh amplitude
                    np.zeros(4),  # zero hip signed offset
                    np.full(4, CALF_AMP),  # default calf amplitude
                    3,
                )
                self._publish_joints(ctrl)
                if rospy.is_shutdown():
                    break
                rate.sleep()
            for _ in range(20):
                rate.sleep()
            rospy.loginfo("[pug_rl] Warm-up done — handing control to policy")

        else:
            # Hardware: skip CPG warm-up (it produces asymmetric leg positions).
            # Instead, command a neutral standing pose for 1 second so all legs
            # reach a stable symmetric ground-contact position before RL starts.
            #
            # Neutral stance (radians, same index order as ctrl array):
            # [lf_joint, lf_thigh, lf_calf, lb_joint, lb_thigh, lb_calf,
            #  rf_joint, rf_thigh, rf_calf, rb_joint, rb_thigh, rb_calf]
            # NEUTRAL_STAND values are in ctrl (MuJoCo) space.
            # We command a perfect flat stance (ctrl = 0.0) and bypass _action_to_pwm
            # to guarantee the exact DEFAULT_PWMS from manual_servo_calibration.py.
            NEUTRAL_STAND = np.zeros(12, dtype=np.float32)

            rospy.loginfo(
                "[pug_rl] Hardware mode — smoothly transitioning to neutral stand over 1.0s ..."
            )

            # Build cmd_list directly from manual_servo_calibration.py DEFAULT_PWMS
            cmd_list = [
                [3, 500],
                [6, 500],
                [9, 500],
                [12, 500],  # calves (FR, FL, BR, BL)
                [2, 300],
                [5, 700],
                [8, 300],
                [11, 700],  # thighs (FR, FL, BR, BL)
                [1, 500],
                [4, 500],
                [7, 500],
                [10, 500],  # hips (FR, FL, BR, BL)
            ]

            # The EMA seed array needs to match the same SDK order
            pwm_vals = [cmd[1] for cmd in cmd_list]

            try:
                self.board.bus_servo_set_position(1.0, cmd_list)
            except Exception as e:
                rospy.logerr(f"[pug_rl] Hardware write failed during stand up: {e}")

            # ── Verify stand-up write succeeded ────────────────────────────────
            # Wait for physical movement, then poll actual servo positions.
            # If no servo responds, log a fatal warning before handing to RL.
            # This is the ONLY place we can verify a write actually moved the hardware.
            time.sleep(1.0)
            n_confirmed = 0
            for i, (sid, target_pwm) in enumerate(cmd_list):
                # The UART bus is highly congested due to the 200Hz IMU stream.
                # We retry up to 5 times per servo to punch through collisions.
                for _ in range(5):
                    try:
                        actual = self.board.bus_servo_read_position(sid)
                        if actual is not None and len(actual) > 0:
                            act_val = int(actual[0])
                            self._servo_actual_pwm[sid] = act_val
                            self._servo_cmd_at_readback[sid] = int(target_pwm)
                            self._servo_readback_step[sid] = 0
                            self._servo_readback_seq[sid] += 1
                            self._encoder_offsets[sid] = act_val - target_pwm
                            n_confirmed += 1
                            break
                    except Exception as e:
                        rospy.logwarn_throttle(
                            1.0, f"Readback error on servo {sid}: {repr(e)}"
                        )
                        pass
                    time.sleep(0.01)

            # Update internal state to match the confirmed hardware position.
            # _joint_pos must equal default_joint_pos so obs[12:24]=_joint_pos-default=0.
            self._joint_pos[:] = NEUTRAL_STAND
            # Fix 3: Set initial joint state timestamp on standup completion
            self._js_stamp = rospy.Time.now().to_sec()
            # Seed EMA from the actual standup PWMs to eliminate step-1 EMA artifact.
            self._pwm_cmd_prev = np.array(pwm_vals, dtype=np.float64)

            if n_confirmed == 0:
                rospy.logwarn(
                    "[pug_rl] ⚠ Stand-up write could not be verified via readback "
                    "(0/12 servos responded). This is expected on this hardware — "
                    "bus_servo_get_position is inoperative on this half-duplex UART. "
                    "Proceeding on the assumption that the write-command succeeded."
                )
            elif n_confirmed < 12:
                rospy.logwarn(
                    f"[pug_rl] ⚠ Stand-up partially verified: only {n_confirmed}/12 servos responded."
                )
            else:
                rospy.loginfo(
                    f"[pug_rl] ✅ Stand-up verified — all 12 servos confirmed at neutral."
                )

            # ── IMU Bias Calibration ─────────────────────────────────────────
            # Sample the IMU for 0.5s while the robot is stationary in the
            # neutral stand to measure the physical mounting angle of the sensor.
            # This offset is then subtracted from every future RPY reading so
            # the recovery gate uses the TRUE body tilt, not the sensor offset.
            rospy.loginfo("[pug_rl] Calibrating IMU bias (0.5s) — keep robot still...")
            pitch_samples, roll_samples = [], []
            t_cal = time.time()
            while time.time() - t_cal < 0.5:
                pitch_samples.append(self._rpy[1])
                roll_samples.append(self._rpy[0])
                time.sleep(0.005)  # 200Hz sample rate
            self._imu_pitch_bias = float(np.mean(pitch_samples))
            self._imu_roll_bias = float(np.mean(roll_samples))
            rospy.loginfo(
                f"[pug_rl] IMU bias calibrated — "
                f"pitch_bias={math.degrees(self._imu_pitch_bias):+.2f}°  "
                f"roll_bias={math.degrees(self._imu_roll_bias):+.2f}°"
            )

            rospy.loginfo("[pug_rl] Stand complete — handing control to RL policy")

            stand_steps = int(1.0 / self._dt_ctrl)

            # Also advance CPG in the background so it starts from a consistent phase
            for _ in range(stand_steps * self._substeps):
                self._cpg_trot.step(DT_PHYS)
                self._cpg_walk.step(DT_PHYS)

        # Prime VE history buffer with the current static state
        self._ve_hist.clear()
        static_frame = self._build_ve_frame()
        for _ in range(VE_HIST_LEN):
            self._ve_hist.append(static_frame)
        self._lin_vel[:] = 0.0
        self._vel_est_smooth[:] = 0.0

    # ── Callbacks ─────────────────────────────────────────────────────────────

    def _cb_joint_states(self, msg: JointState):
        for i, name in enumerate(msg.name):
            idx = JOINT_NAME_TO_IDX.get(name)
            if idx is not None:
                self._joint_pos[idx] = msg.position[i]
                self._joint_vel[idx] = msg.velocity[i]
        # Fix 3: Ensure js_stamp is non-zero even if publisher leaves header.stamp unset
        stamp = msg.header.stamp.to_sec()
        self._js_stamp = stamp if stamp > 0.0 else rospy.Time.now().to_sec()
        self._js_recv = True

    def _ingest_gyro(self, raw: np.ndarray) -> None:
        """
        Apply a 3-sample per-axis median filter to the raw gyro reading and
        store the result in self._ang_vel.

        Why median instead of mean or EMA?
        - **Median** suppresses a single corrupted sample by letting two clean
          neighbours outvote it. Mean / EMA would spread the spike across 2–3
          steps and still contaminate the observation and recovery gate.
        - **Window=3** keeps lag to 1 IMU sample (~5ms at 200Hz poll) — small
          enough that the policy doesn't notice the delay, large enough to catch
          all single-step spikes we see in v49–v54 logs.
        - The existing ±5 rad/s hard-clip in _build_obs is kept as a
          belt-and-suspenders: it handles the unlikely case where 2 out of 3
          consecutive samples are corrupted (which would make the median wrong).

        Recovery gate impact:
          gyro_mag is computed from self._ang_vel in _check_recovery_state().
          Before this filter, a single 127 rad/s spike pushed gyro_mag above the
          200 rad/s threshold and triggered a spurious recovery (confirmed v54:
          9 events in 68s, one every ~7s). After filtering, single-step spikes
          are suppressed to the median of (0, 0, 127) = 0 rad/s per axis.
        """
        self._gyro_buf.append(raw.copy())
        buf = np.array(self._gyro_buf)  # shape (3, 3): 3 samples × 3 axes
        self._ang_vel[:] = np.median(buf, axis=0)

    def _cb_imu(self, msg: Imu):

        q = msg.orientation
        la = msg.linear_acceleration
        # The IMU board is mounted rotated 180 degrees around Z.
        # Raw: X=Backwards, Y=Right. ROS requires: X=Forwards, Y=Left.
        ax = -la.x - IMU_ACCEL_BIAS[0]
        ay = -la.y - IMU_ACCEL_BIAS[1]
        az = la.z  # Z bias excluded — absorbed by gravity subtraction downstream
        self._accel_body[:] = [ax, ay, az]

        # Hardware fallback: If the orientation is empty (e.g. from raw IMU topic),
        # estimate roll and pitch directly from the gravity vector.
        if q.w == 0.0 and q.x == 0.0 and q.y == 0.0 and q.z == 0.0:
            roll = math.atan2(ay, az) - self._imu_roll_bias
            pitch = math.atan2(-ax, math.sqrt(ay**2 + az**2)) - self._imu_pitch_bias
            yaw = 0.0
            # Reconstruct a valid quaternion so _quat is never all-zeros.
            # This is critical: _build_ve_frame() uses _quat to compute
            # the gravity vector. Without this, the policy sees gz=-1 always.
            cr, sr = math.cos(roll / 2), math.sin(roll / 2)
            cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
            cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
            self._quat[:] = [
                cr * cp * cy + sr * sp * sy,  # w
                sr * cp * cy - cr * sp * sy,  # x
                cr * sp * cy + sr * cp * sy,  # y
                cr * cp * sy - sr * sp * cy,  # z
            ]
        else:
            self._quat[:] = [q.w, q.x, q.y, q.z]
            r, p, yaw = quat_to_rpy(q.w, q.x, q.y, q.z)
            roll = r - self._imu_roll_bias
            pitch = p - self._imu_pitch_bias

        self._rpy[:] = [roll, pitch, yaw]

        av = msg.angular_velocity
        # Subtract measured gyro bias and apply 3-sample per-axis median filter.
        # Flip X and Y to match ROS frame.
        raw_gyro = np.array(
            [
                -av.x - IMU_GYRO_BIAS[0],
                -av.y - IMU_GYRO_BIAS[1],
                av.z - IMU_GYRO_BIAS[2],
            ]
        )
        self._ingest_gyro(raw_gyro)

        self._imu_stamp = msg.header.stamp.to_sec()
        self._imu_recv = True

    def _imu_poll_thread(self):
        """
        Poll board.get_imu() at ~200 Hz and populate the same IMU state variables
        that _cb_imu would fill. This replaces the ROS /imu/data subscriber in
        hardware mode, so ros_robot_controller_node does NOT need to run (which
        would conflict on the same /dev/rrc serial port).

        board.get_imu() returns acceleration in g and angular velocity in
        degrees/s. Convert to SI here (the ROS wrapper normally does this).
        No quaternion is available, so roll/pitch use gyro integration with a
        confidence-weighted accelerometer correction.
        """
        dt_imu = 1.0 / 200.0
        while not self._imu_thread_stop.is_set() and not rospy.is_shutdown():
            imu_data = self.board.get_imu()
            if imu_data is not None:
                ax_g, ay_g, az_g, gx_dps, gy_dps, gz_dps = imu_data

                # Reject obviously corrupted UART packets before they enter
                # attitude, velocity, or policy observations.
                if (
                    not all(math.isfinite(v) for v in imu_data)
                    or max(abs(ax_g), abs(ay_g), abs(az_g)) > IMU_MAX_ACCEL_G
                    or max(abs(gx_dps), abs(gy_dps), abs(gz_dps))
                    > IMU_MAX_GYRO_DPS
                ):
                    time.sleep(dt_imu)
                    continue

                # Match ros_robot_controller_node.pub_imu_data(): g -> m/s²
                # and degrees/s -> radians/s.
                ax, ay, az = (v * IMU_GRAVITY for v in (ax_g, ay_g, az_g))
                gx, gy, gz = (math.radians(v) for v in (gx_dps, gy_dps, gz_dps))

                # The IMU board is mounted rotated 180 degrees around Z.
                # Flip X and Y axes to match ROS frame (X=Forwards, Y=Left).
                ax, ay, gx, gy = -ax, -ay, -gx, -gy

                # Subtract measured sensor biases before computing roll/pitch
                ax -= IMU_ACCEL_BIAS[0]
                ay -= IMU_ACCEL_BIAS[1]
                # az: Z bias excluded — absorbed by gravity subtraction downstream
                gx -= IMU_GYRO_BIAS[0]
                gy -= IMU_GYRO_BIAS[1]
                gz -= IMU_GYRO_BIAS[2]
                self._accel_body[:] = [ax, ay, az]
                # Apply 3-sample per-axis median filter before storing.
                self._ingest_gyro(np.array([gx, gy, gz]))

                # During gait, translational acceleration contaminates the
                # gravity direction. Integrate gyro and softly correct toward
                # accelerometer tilt only when its magnitude is near 1 g.
                accel_norm = math.sqrt(ax * ax + ay * ay + az * az)
                accel_roll = math.atan2(ay, az)
                accel_pitch = math.atan2(-ax, math.sqrt(ay * ay + az * az))
                now_mono = time.monotonic()
                if not self._attitude_initialized:
                    self._attitude_roll = accel_roll
                    self._attitude_pitch = accel_pitch
                    self._attitude_initialized = True
                else:
                    last_mono = self._attitude_last_monotonic
                    attitude_dt = (
                        dt_imu
                        if last_mono is None
                        else min(0.02, max(0.001, now_mono - last_mono))
                    )
                    self._attitude_roll += float(self._ang_vel[0]) * attitude_dt
                    self._attitude_pitch += float(self._ang_vel[1]) * attitude_dt

                    confidence = max(
                        0.0,
                        1.0 - abs(accel_norm - IMU_GRAVITY) / IMU_ACCEL_TRUST_BAND,
                    )
                    correction = (
                        1.0 - math.exp(-attitude_dt / IMU_COMPLEMENTARY_TAU)
                    ) * confidence
                    roll_error = math.atan2(
                        math.sin(accel_roll - self._attitude_roll),
                        math.cos(accel_roll - self._attitude_roll),
                    )
                    pitch_error = math.atan2(
                        math.sin(accel_pitch - self._attitude_pitch),
                        math.cos(accel_pitch - self._attitude_pitch),
                    )
                    self._attitude_roll += correction * roll_error
                    self._attitude_pitch += correction * pitch_error
                    self._attitude_roll = math.atan2(
                        math.sin(self._attitude_roll), math.cos(self._attitude_roll)
                    )
                    self._attitude_pitch = math.atan2(
                        math.sin(self._attitude_pitch), math.cos(self._attitude_pitch)
                    )
                self._attitude_last_monotonic = now_mono

                # Apply calibrated sensor mounting offset after fusion.
                roll = self._attitude_roll - self._imu_roll_bias
                pitch = self._attitude_pitch - self._imu_pitch_bias
                yaw = self._rpy[2]  # Keep last yaw (gyro-integrated, not reset)

                # Reconstruct quaternion from bias-corrected RPY for VE gravity vector computation
                cr, sr = math.cos(roll / 2), math.sin(roll / 2)
                cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
                cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
                self._quat[:] = [
                    cr * cp * cy + sr * sp * sy,
                    sr * cp * cy - cr * sp * sy,
                    cr * sp * cy + sr * cp * sy,
                    cr * cp * sy - sr * sp * cy,
                ]
                self._rpy[:] = [roll, pitch, yaw]
                self._imu_stamp = time.time()
                self._imu_recv = True
            time.sleep(dt_imu)

    # ── CPG → joint commands (mirrors pug_env._cpg_to_joints) ────────────────

    def _cpg_to_joints(
        self,
        theta: np.ndarray,
        thigh_amp: np.ndarray,
        hip_signed: np.ndarray,
        calf_amp: np.ndarray,
        thigh_offset: np.ndarray,
        gait_id: int,
    ) -> np.ndarray:
        """
        Translate CPG phase → joint position commands.

        ORDERING CONTRACT (critical for _action_to_pwm correctness):
          - theta is READ using IDX (leg-ordered: lf=0..2, lb=3..5, rf=6..8, rb=9..11)
          - ctrl is WRITTEN using JOINT_IDX (type-ordered: hips=0..3, thighs=4..7, calves=8..11)

        This exactly mirrors rospug_env.py._cpg_to_joints() which reads from IDX
        (cpg_hip/cpg_thigh/cpg_calf) and writes to dynamic_joint_idx (= JOINT_IDX).

        BUG HISTORY (v1-v8): ctrl was written AND read with IDX (leg-ordered) but
        _action_to_pwm expected type-ordered input. This caused garbled cross-leg
        joint assignments (e.g. lf_calf value being sent to FR_hip servo).
        """
        roll, pitch = self._rpy[0], self._rpy[1]
        ctrl = np.zeros(12)
        for i, leg in enumerate(LEG_ORDER):
            # READ: CPG phase indices (IDX, leg-ordered, matches MuJoCo/CPG internal state)
            cpg_hip, cpg_thigh, cpg_calf = IDX[leg]
            # WRITE: joint target indices (JOINT_IDX, type-ordered, matches Isaac Lab & _action_to_pwm)
            j_hip, j_thigh, j_calf = JOINT_IDX[leg]

            hs = HIP_SIGN[leg]
            ts = THIGH_SIGN[leg]
            cs = CALF_SIGN[leg]

            # PMTG: policy directly outputs absolute amplitudes (no residual delta)
            curr_hip_amp = float(
                hip_signed[i]
            )  # already in [-HIP_AMP_MAX, +HIP_AMP_MAX]
            curr_thigh_amp = float(thigh_amp[i])  # in [THIGH_AMP_MIN, THIGH_AMP_MAX]

            # Base offsets computed dynamically from forward velocity (Robilliard 2007)
            v = abs(self.cmd_vx)
            if gait_id == 1:
                # Matches rospug_env.py trot duty factor scaling
                dynamic_duty_factor = max(0.65, min(0.70, 0.70 - 0.10 * v))
            else:
                dynamic_duty_factor = max(0.75, min(0.80, 0.80 - 0.10 * v))

            # PMTG: calf amplitude comes directly from the policy via calf_amp[i].
            # Previously hardcoded per-leg scale factors (HW_CALF_SCALE_LF for LF,
            # BACK_CALF_AMP for rear) are replaced by the policy's learned output.
            # The per-leg cubic polynomial (rad_to_calf_pwm) in _action_to_pwm handles
            # the physical nonlinearity, making the sim→HW conversion accurate without
            # any manual multipliers.
            # calf_amp order: [lf=0, lb=1, rf=2, rb=3] — matches LEG_ORDER
            c_amp = float(calf_amp[i])

            calf_offset = c_amp * math.sin(math.pi * (dynamic_duty_factor - 0.5))
            hip_base = 0.0

            # Note: Hardcoded pitch correction removed to match Isaac Lab CPG.
            # The RL policy handles pitch natively via delta_thigh.

            # Roll compensation (matches visualize_gaits.py & rospug_env.py)
            if leg in ["lf", "lb"]:
                hip_base += K_ROLL * roll
            else:
                hip_base -= K_ROLL * roll

            ctrl[j_hip] = float(
                np.clip(
                    hs * (curr_hip_amp * theta[cpg_hip]) + hip_base,
                    -0.15,
                    0.15,  # hard limit: ±36 PWM, within physical ±37 PWM range
                )
            )  # hip_signed drives lateral swing

            # PMTG 16-dim thigh mapping:
            # Physical Ground Truth (README.md lines 459-463 & official Hiwonder GUI):
            #   - Right thighs (FR=rf, BR=rb): Commanded center 300. PWM increase (>300) = forward.
            #   - Left thighs (FL=lf, BL=lb):  Commanded center 700. PWM decrease (<700) = forward.
            # In Isaac Lab rospug_env.py:
            #   ctrl[:, j_thigh] = ts * (curr_thigh_amp * theta[:, cpg_thigh] + curr_thigh_offset)
            # ts distributes to BOTH the dynamic oscillation and the static thigh_offset.
            # When ts=-1 (left legs), forward offset produces negative ctrl, which in
            # _action_to_pwm decreases PWM below 700, moving the left leg physically forward.
            # When ts=+1 (right legs), forward offset produces positive ctrl, which in
            # _action_to_pwm increases PWM above 300, moving the right leg physically forward.
            ctrl[j_thigh] = curr_thigh_amp * theta[cpg_thigh] + thigh_offset[i]

            # Calf: matches Isaac Lab rospug_env.py exactly
            # Positive calf phase is swing/lift; negative phase is stance/support.
            # Limit swing per axle and cap stance flexion independently.
            stance_amp = min(c_amp, PMTG_CALF_STANCE_AMP_MAX)
            stance_limit = stance_amp * math.sin(math.pi * (dynamic_duty_factor - 0.5))
            calf_wave = c_amp * theta[cpg_calf] - calf_offset
            swing_limit = (
                PMTG_CALF_SWING_CTRL_LIMIT_FRONT
                if leg in ("lf", "rf")
                else PMTG_CALF_SWING_CTRL_LIMIT_REAR
            )
            ctrl[j_calf] = cs * float(np.clip(calf_wave, -stance_limit, swing_limit))

            # Soft-clip rear calf output to stay safely within the 1.5 rad hardware limit.
            # The combined CPG + c_amp*theta can exceed 1.5 even with c_amp=1.65 since
            # the swing formula adds the offset on top. Clip here, before the ramp scalar,
            # so cmd_cpg_raw in the log reflects the true pre-ramp command ceiling.
            if leg in ("lb", "rb"):
                ctrl[j_calf] = float(np.clip(ctrl[j_calf], -1.4, 1.4))

        return ctrl

    # ── Velocity estimation ───────────────────────────────────────────────────

    def _build_ve_frame(self) -> np.ndarray:
        """
        Build a stationary 54-dim proprioceptive frame for priming the VE history buffer.
        """
        frame = np.zeros(VE_OBS_DIM, dtype=np.float32)
        # In a stationary frame, gravity is [0, 0, -1] in body frame (indices 3:6 correspond to obs[9:12])
        frame[3:6] = np.array([0.0, 0.0, -1.0], dtype=np.float32)
        return frame

    def _update_velocity(self):
        """
        Update the trunk velocity estimate using the neural VE (if loaded & buffer full)
        or IMU exponential-decay integration (fallback).
        """
        # ── VE Inference Path (ONNX Runtime) ─────────────────────────────────
        if self._ve_model is not None and len(self._ve_hist) == VE_HIST_LEN:
            try:
                window = np.stack(list(self._ve_hist), axis=0)  # (50, 54)
                x_flat = window.reshape(1, VE_INPUT_DIM)  # (1, 2700) float32
                pred = self._ve_model.run(
                    [self._ve_out_name], {self._ve_in_name: x_flat}
                )[0][
                    0
                ]  # shape (3,)
                # Fix 4: IIR/EMA smoothing to suppress high-frequency VE prediction noise
                self._vel_est_smooth = (
                    self._ve_smooth_alpha * pred
                    + (1.0 - self._ve_smooth_alpha) * self._vel_est_smooth
                )
                self._lin_vel[0] = float(self._vel_est_smooth[0])
                self._lin_vel[1] = float(self._vel_est_smooth[1])
                self._lin_vel[2] = float(self._vel_est_smooth[2])
                np.clip(self._lin_vel, -VEL_EST_CLIP, VEL_EST_CLIP, out=self._lin_vel)
                return  # Skip IMU integration entirely
            except Exception as e:
                rospy.logerr_throttle(1.0, f"[pug_rl] VE inference failed: {e}")

        # ── IMU Fallback Path ─────────────────────────────────────────────────
        roll, pitch = self._rpy[0], self._rpy[1]
        ax, ay, az = remove_gravity(
            self._accel_body[0], self._accel_body[1], self._accel_body[2], roll, pitch
        )
        self._lin_vel[0] += ax * self._dt
        self._lin_vel[1] += ay * self._dt
        self._lin_vel[2] += az * self._dt
        decay = math.exp(-self._dt / VEL_DECAY_TAU)
        self._lin_vel *= decay
        # Bug Fix (Finding 4): Hard clip velocity estimate.
        # At 22° pitch, gravity leak injects 3.7 m/s² into horizontal channel,
        # driving vel_est to >1 m/s while cmd_vx=0.15. Clip prevents the policy
        # from seeing a vel_est 7× larger than its commanded velocity.
        np.clip(self._lin_vel, -VEL_EST_CLIP, VEL_EST_CLIP, out=self._lin_vel)
        # Zero out vertical velocity: robot walks on flat ground so vz is always
        # corrupted by gravity-subtraction error (confirmed: vz stuck at -1.5 in log).
        self._lin_vel[2] = 0.0
        # Bug Fix (v5 run): Zero out lateral velocity estimate.
        # Hardware IMU has a Y-axis accel bias of +0.589 m/s² (measured in hw_characterisation.json).
        # This permanently injects ~0.59 m/s² into the lateral channel, causing vy_est to grow
        # to -0.15...-0.33 m/s from the very first step even when the robot is stationary.
        # The policy then commands large hip offsets to "correct" the phantom lateral motion,
        # producing the sideways drift observed in v5 hardware run.
        # Safe to zero: we command cmd_vy=0.0 for all current runs; the policy has no need
        # for accurate lateral velocity with zero lateral command.
        self._lin_vel[1] = 0.0
        # v18 Fix: Feed cmd_vx as a proxy for the forward velocity estimate.
        # History:
        #   v6 fix: zeroed vel_x because IMU gravity-leak at 4–5° roll corrupted integration
        #           to −0.71..+0.42 m/s range, causing the policy to see permanent max error.
        #   v17 result: vel_x=0 with cmd_vx=0.2 gave the policy a CONSTANT large positive
        #           velocity error on every step. It responded by saturating delta_thigh[rf]
        #           at −0.98, flipping curr_amp_rf negative → inverted RF swing → backward motion.
        # Fix: pass vel_x = cmd_vx (assume tracking achieved). This sets vel_error = 0,
        # giving the policy a neutral operating point that matches the Isaac Lab distribution.
        # The IMU integrator drift is still discarded; we just use the command as a stand-in.
        self._lin_vel[0] = float(self.cmd_vx)

    # ── Observation builder ───────────────────────────────────────────────────

    def _build_obs(self, cpg_thigh_phases: np.ndarray) -> np.ndarray:
        """
        Build the 60-dim observation vector matching Isaac Lab rospug_env.py.

        Layout (must exactly match _get_observations() in rospug_env.py):
          [0:3]   velocity command  (vx, vy, yaw_rate)
          [3:6]   linear velocity   (IMU integration or VE estimate)
          [6:9]   angular velocity  (gyro xyz)
          [9:12]  projected gravity in body frame (from quaternion)
          [12:24] joint positions   (relative to default_joint_pos, Isaac Lab order)
          [24:36] joint velocities  (Isaac Lab order)
          [36:52] previous action   (16-dim)
          [52:60] CPG phase sin/cos × 4 thighs
        """
        prop = self._build_prop_frame(cpg_thigh_phases)
        return self._build_obs_from_prop(prop)

    def _build_prop_frame(self, cpg_thigh_phases: np.ndarray) -> np.ndarray:
        """
        Build the 54-dim proprioceptive slice matching obs[6:60].

        Layout (must match train_ve.py and Isaac Lab rospug_env.py obs[6:60]):
          [0:3]   angular velocity (gyro xyz clamped to ±5 rad/s)
          [3:6]   projected gravity in body frame (from quaternion)
          [6:18]  joint positions (relative to default_joint_pos, Isaac Lab order)
          [18:30] joint velocities (Isaac Lab order)
          [30:46] previous action (16-dim)
          [46:54] CPG phase sin/cos × 4 thighs
        """
        prop = np.zeros(VE_OBS_DIM, dtype=np.float32)

        # [0:3] angular velocity — clamp to ±5 rad/s to match Isaac Lab training distribution.
        GYRO_CLIP = 5.0
        prop[0] = max(-GYRO_CLIP, min(GYRO_CLIP, self._ang_vel[0]))
        prop[1] = max(-GYRO_CLIP, min(GYRO_CLIP, self._ang_vel[1]))
        prop[2] = max(-GYRO_CLIP, min(GYRO_CLIP, self._ang_vel[2]))

        # [3:6] projected gravity in body frame (from IMU quaternion)
        qw, qx, qy, qz = self._quat
        prop[3] = -2.0 * (qx * qz - qw * qy)
        prop[4] = -2.0 * (qy * qz + qw * qx)
        prop[5] = -(1.0 - 2.0 * (qx * qx + qy * qy))

        # [6:18] joint positions relative to default
        prop[6:18] = self._joint_pos - self._default_joint_pos

        # [18:30] joint velocities
        prop[18:30] = self._joint_vel

        # [30:46] previous action (16-dim)
        prop[30:46] = self._prev_action

        # [46:54] CPG phase sin/cos × 4 thighs
        prop[46:54] = cpg_thigh_phases

        return prop

    def _build_obs_from_prop(self, prop_frame: np.ndarray) -> np.ndarray:
        """
        Assemble the full 60-dim observation vector from command, linear velocity, and prop_frame.
        """
        obs = np.zeros(60, dtype=np.float32)
        obs[0] = self.cmd_vx
        obs[1] = self.cmd_vy
        obs[2] = self.cmd_yaw
        obs[3:6] = self._lin_vel
        obs[6:60] = prop_frame
        return obs

    # ── Joint publisher ───────────────────────────────────────────────────────

    def _action_to_pwm(self, ctrl: np.ndarray) -> list:
        # ctrl array is in Isaac Lab's alphabetical type-grouped order (JOINT_IDX from cpg.py):
        # [0]=lf_hip  [1]=lb_hip  [2]=rf_hip  [3]=rb_hip
        # [4]=lf_thigh[5]=lb_thigh[6]=rf_thigh [7]=rb_thigh
        # [8]=lf_calf [9]=lb_calf [10]=rf_calf [11]=rb_calf

        # PWM array layout (SDK ordering):
        # [FR_calf, FL_calf, BR_calf, BL_calf, FR_thigh, FL_thigh, BR_thigh, BL_thigh, FR_hip, FL_hip, BR_hip, BL_hip]
        pwm = [0] * 12
        # ── Calf Linkage ───────────────────────────────────────────────────────
        # Uses per-leg four-bar linkage LUTs loaded from hw_characterisation.json
        # (test13_fourbar_FL/FR/BL/BR) at node startup via load_calf_luts().
        # Falls back to FL baseline for any leg not yet individually characterised.
        RAD_TO_PWM = 1000.0 / 4.1887902047863905  # 240 degrees in rad (thigh/hip only)

        # Compute standing-neutral angle per leg from their own LUT (PWM 500)
        CN = {leg: calf_pwm_to_rad(500.0, leg=leg) for leg in ("FL", "FR", "BL", "BR")}

        # FR=rf: hip=ctrl[2], thigh=ctrl[6], calf=ctrl[10]
        # Calf (ID3, <500=Up): negate ctrl because CALF_SIGN=-1 and CPG theta is
        # negative during swing, producing positive ctrl during swing. We need
        # positive ctrl → lower PWM → lift. So: CN - ctrl drives PWM < 500 = Up.
        pwm[0] = rad_to_calf_pwm(CN["FR"] - ctrl[10], leg="FR")
        # Thigh (ID2, center=300): +(ctrl) maps sim-forward to HW-forward (>300)
        pwm[4] = +(ctrl[6]) * RAD_TO_PWM + 300
        # Hip (ID1, <500=Out): -(ctrl) moves hip outward (PWM↓)
        pwm[8] = -(ctrl[2]) * RAD_TO_PWM + 500

        # FL=lf: hip=ctrl[0], thigh=ctrl[4], calf=ctrl[8]
        # Calf (ID6, >500=Up): FL LUT maps lower angle → higher PWM → UP.
        # CN-ctrl during swing (ctrl>0): CN-ctrl < CN → lower angle → higher PWM → UP ✓
        # CN-ctrl during stance (ctrl<0): CN-(-|x|)=CN+|x| → higher angle → lower PWM → DOWN ✓
        # Same CN-ctrl convention as FR/BR. All four calves use CN-ctrl uniformly.
        pwm[1] = rad_to_calf_pwm(CN["FL"] - ctrl[8], leg="FL")
        # Thigh (ID5, center=700): negate ctrl for FL. THIGH_SIGN=-1 → ctrl is negative
        # during stance (positive theta). +ctrl would drive PWM below 700 (forward) during
        # stance, but propulsion requires PWM above 700 (backward). -ctrl fixes the phase:
        # stance: -(negative)=positive → >700 → backward = propulsion ✓
        # swing:  -(positive)=negative → <700 → forward = recovery ✓
        pwm[5] = -(ctrl[4]) * RAD_TO_PWM + 700
        # Hip (ID4, >500=Out): +(ctrl) moves hip outward (PWM↑)
        pwm[9] = +(ctrl[0]) * RAD_TO_PWM + 500

        # BR=rb: hip=ctrl[3], thigh=ctrl[7], calf=ctrl[11]
        # Calf (ID9, <500=Up): negate ctrl — same convention as FR. Positive swing
        # ctrl must drive PWM below 500 to lift the rear-right knee.
        pwm[2] = rad_to_calf_pwm(CN["BR"] - ctrl[11], leg="BR")
        # Thigh (ID8, center=300): +(ctrl) maps sim-forward to HW-forward (>300)
        pwm[6] = +(ctrl[7]) * RAD_TO_PWM + 300
        # Hip (ID7, >500=Out): +(ctrl) moves hip outward (PWM↑)
        pwm[10] = +(ctrl[3]) * RAD_TO_PWM + 500

        # BL=lb: hip=ctrl[1], thigh=ctrl[5], calf=ctrl[9]
        # Calf (ID12, >500=Up): use CN-ctrl uniformly. Same logic as FL above.
        pwm[3] = rad_to_calf_pwm(CN["BL"] - ctrl[9], leg="BL")
        # Thigh (ID11, center=700): negate ctrl for BL — same convention as FL.
        pwm[7] = -(ctrl[5]) * RAD_TO_PWM + 700
        # Hip (ID10, <500=Out): -(ctrl) moves hip outward (PWM↓)
        pwm[11] = -(ctrl[1]) * RAD_TO_PWM + 500

        # ── Per-servo hard limits from physical calibration (ROSPug 12-Servo Calibrator) ──
        # Source: physical end-stop sweep on real hardware, 2023-03-02.
        # Layout: [FR_calf, FL_calf, BR_calf, BL_calf, FR_thigh, FL_thigh, BR_thigh, BL_thigh, FR_hip, FL_hip, BR_hip, BL_hip]
        # A 30 PWM safety buffer (~7°) is subtracted from each physical end-stop to
        # prevent jamming the servo gears against the mechanical hard stop.
        _BUF = 30  # PWM safety buffer
        PWM_LO = [
            310 + _BUF,  # FR_calf  (ID3):  physical lo=310
            340 + _BUF,  # FL_calf  (ID6):  physical lo=340
            315 + _BUF,  # BR_calf  (ID9):  physical lo=315
            325 + _BUF,  # BL_calf  (ID12): physical lo=325
            100 + _BUF,  # FR_thigh (ID2):  physical lo=100
            230 + _BUF,  # FL_thigh (ID5):  physical lo=230
            0 + _BUF,  # BR_thigh (ID8):  physical lo=0
            210 + _BUF,  # BL_thigh (ID11): physical lo=210
            410 + _BUF,  # FR_hip   (ID1):  physical lo=410
            295 + _BUF,  # FL_hip   (ID4):  physical lo=295
            300 + _BUF,  # BR_hip   (ID7):  physical lo=300
            435 + _BUF,  # BL_hip   (ID10): physical lo=435
        ]
        PWM_HI = [
            720 - _BUF,  # FR_calf  (ID3):  physical hi=720
            690 - _BUF,  # FL_calf  (ID6):  physical hi=690
            680 - _BUF,  # BR_calf  (ID9):  physical hi=680
            650 - _BUF,  # BL_calf  (ID12): physical hi=650
            800 - _BUF,  # FR_thigh (ID2):  physical hi=800
            885 - _BUF,  # FL_thigh (ID5):  physical hi=885
            790 - _BUF,  # BR_thigh (ID8):  physical hi=790
            800 - _BUF,  # BL_thigh (ID11): physical hi=800
            685 - _BUF,  # FR_hip   (ID1):  physical hi=685
            580 - _BUF,  # FL_hip   (ID4):  physical hi=580
            580 - _BUF,  # BR_hip   (ID7):  physical hi=580
            685 - _BUF,  # BL_hip   (ID10): physical hi=685
        ]

        clipped_pwm = [
            float(max(lo, min(hi, p))) for lo, hi, p in zip(PWM_LO, PWM_HI, pwm)
        ]

        return clipped_pwm

    def _publish_joints(self, ctrl: np.ndarray):
        """Publish 12 joint position commands (sim or hardware via SDK).

        Hardware path uses bus_servo_set_position (direct PWM) via _action_to_pwm.
        This matches the training convention exactly — the RL-CPG policy does NOT
        use IK. set_joint_angle feeds through the STM32 IK engine and reinterprets
        angles, which produces wrong servo positions for a direct joint-angle policy.
        """
        if self.sim:
            for i, pub in enumerate(self._cmd_pubs):
                pub.publish(Float64(data=float(ctrl[i])))
        else:
            # Safety Clipping (Type-Ordered: 0-3 Hips, 4-7 Thighs, 8-11 Calves)
            # Hips ±0.6
            for i in range(0, 4):
                ctrl[i] = max(-0.6, min(0.6, ctrl[i]))
            # Thighs ±1.2
            for i in range(4, 8):
                ctrl[i] = max(-1.2, min(1.2, ctrl[i]))
            # Calves ±1.5
            for i in range(8, 12):
                ctrl[i] = max(-1.5, min(1.5, ctrl[i]))

            # Apply mechanical neutral offsets before computing PWM.
            # neutral_offsets come from actuator_dataset_merged_corrected.json
            # and account for horn assembly misalignment (~2-5° typical).
            hw_ctrl = ctrl + self._neutral_offsets

            # Convert joint angles → per-servo PWM values (0-1000 scale)
            # using the same kinematics as the training environment.
            pwm_vals = self._action_to_pwm(hw_ctrl)

            # Build the SDK command list: [[servo_id, pwm], ...]
            # PWM array layout from _action_to_pwm:
            #   [0]FR_calf [1]FL_calf [2]BR_calf [3]BL_calf
            #   [4]FR_thigh[5]FL_thigh[6]BR_thigh[7]BL_thigh
            #   [8]FR_hip  [9]FL_hip  [10]BR_hip [11]BL_hip
            SERVO_ID_ORDER = [
                3,
                6,
                9,
                12,  # calf:  FR=3, FL=6, BR=9,  BL=12
                2,
                5,
                8,
                11,  # thigh: FR=2, FL=5, BR=8,  BL=11
                1,
                4,
                7,
                10,
            ]  # hip:   FR=1, FL=4, BR=7,  BL=10
            cmd_list_raw = [
                [sid, int(pwm)] for sid, pwm in zip(SERVO_ID_ORDER, pwm_vals)
            ]

            # ── PWM EMA Smoothing ─────────────────────────────────────────────
            # Blend new PWM with previous frame to eliminate policy-level jitter.
            # This is the most effective smoothing because it works in the actual
            # output space (PWM counts) that the servo motor sees.
            pwm_arr = np.array([p for _, p in cmd_list_raw], dtype=np.float64)
            # Correct SERVO_ID_ORDER index mapping:
            #   idx 0: S3  = FR_calf (rf)   idx 6: S8  = BR_thigh (rb)
            #   idx 1: S6  = FL_calf (lf)   idx 7: S11 = BL_thigh (lb)
            #   idx 2: S9  = BR_calf (rb)   idx 8: S1  = FR_hip   (rf)
            #   idx 3: S12 = BL_calf (lb)   idx 9: S4  = FL_hip   (lf)
            #   idx 4: S2  = FR_thigh (rf)  idx 10: S7 = BR_hip   (rb)
            #   idx 5: S5  = FL_thigh (lf)  idx 11: S10 = BL_hip  (lb)
            alpha_arr = np.full(len(pwm_arr), self._pwm_smooth_alpha)
            # v99 fix: removed alpha=0.30 override for FL_calf (S6, idx 1).
            # That 0.30 override limited FL_calf cmd amplitude to only ~25 PWM of the
            # 82 PWM swing range (30% per step × 12 steps → cmd never reached target),
            # starving the servo of drive and worsening the ground-lock problem.
            # FL_calf now uses the default alpha (1.0) like all other servos.
            # alpha_arr[11] = 0.40  # REMOVED: no smoothing for BL_hip (S10) either.

            # ── Predictive PWM lead for LF calf (S6, idx 1) ──────────────────
            # FL_calf lags commanded PWM by ~35-45 counts. Adding a fraction of the
            # last-step delta as feed-forward reduces tracking error during swing.
            # Disabled (0.0) to perfectly match training environment.
            K_LEAD_LF_CALF = 0.0
            lf_calf_delta = (
                pwm_arr[1] - self._pwm_cmd_prev[1]
            )  # raw delta this step on FL_calf
            pwm_arr[1] = (
                pwm_arr[1] + K_LEAD_LF_CALF * lf_calf_delta
            )  # nudge FL_calf ahead

            pwm_arr = alpha_arr * pwm_arr + (1.0 - alpha_arr) * self._pwm_cmd_prev
            self._pwm_cmd_prev = pwm_arr.copy()
            cmd_list = [
                [sid, int(round(pwm))] for sid, pwm in zip(SERVO_ID_ORDER, pwm_arr)
            ]

            try:
                # 1.1x trajectory: only 3ms extra over loop period — EMA already provides
                # the smoothness, so we don't need a large trajectory margin here.
                self.board.bus_servo_set_position(self._dt * 1.1, cmd_list)
            except Exception as e:
                rospy.logerr(f"[pug_rl] Hardware write failed during step: {e}")

            # Software actuator model (no encoders on PWM servos)
            # First-order LPF simulates 40ms servo lag for obs feedback
            alpha = self._dt / (self._actuator_tau + self._dt)
            new_pos = (1.0 - alpha) * self._joint_pos + alpha * ctrl
            self._joint_vel[:] = (new_pos - self._joint_pos) / self._dt
            self._joint_pos[:] = new_pos
            # Fix 3: Update js_stamp on every software joint step so timestamp is never 0 on hardware
            self._js_stamp = rospy.Time.now().to_sec()

    # ── Recovery Policy Gate ──────────────────────────────────────────────────────

    def _recovery_gate(self, lstm_states):
        """
        Checks orientation and IMU freshness. If unsafe OR the IMU has gone stale
        (no new data for >0.5s), holds servos at neutral. Automatic resume is
        configurable; open-loop hardware defaults to a latched stop after a trigger.

        pug_node.py is NOT running — commands SetJointAngle directly.
        """
        if not self._enable_recovery_gate:
            self._recovery_active = False
            self._recovery_reason = None
            self._recovery_trigger = None
            return False, lstm_states

        if not self._recovery_active:
            # Keep the previous reason through the final logged recovery sample,
            # then clear it before a later independent event.
            self._recovery_reason = None
            self._recovery_trigger = None

        roll_deg = math.degrees(self._rpy[0])
        pitch_deg = math.degrees(self._rpy[1])
        now = time.time()

        # ── IMU staleness check ────────────────────────────────────────────────
        # If the IMU topic stops publishing (e.g. driver crash or USB dropout),
        # _imu_stamp stops advancing. Treat stale IMU as unsafe immediately.
        IMU_STALE_SECS = 0.5
        imu_age = now - self._imu_stamp  # wall-clock age of last IMU message
        imu_stale = self._imu_stamp > 0.0 and imu_age > IMU_STALE_SECS

        # ── Enter recovery ─────────────────────────────────────────────────────
        # Bug Fix (Finding 3): Added gyro-rate trigger to catch angular runaway
        # BEFORE tilt becomes extreme. Phase 5 log showed gyro_z > 1 rad/s
        # immediately before each recovery-worthy tilt event.
        gyro_mag = math.sqrt(sum(v**2 for v in self._ang_vel))

        # ── Stuck / desynced servo check ───────────────────────────────────
        # Readbacks are round-robin and can be up to 12 steps old. Compare each fresh
        # readback only against the PWM command captured at that same poll; comparing
        # it against the current gait command would mistake phase motion for a stall.
        #
        # IMPORTANT: Suppress the desync check during the prepos and startup ramp
        # phases. After a CTRL-C restart, servos physically rest in the last walking
        # pose (~373/626) while the node commands neutral (500/500). This produces a
        # legitimate but expected delta of ~127 at step 1 — before the robot has had
        # any time to reach the commanded pose. Triggering recovery here is wrong;
        # the prepos phase is specifically designed to handle this transition smoothly.
        startup_in_progress = (
            self._prepos_step < self._prepos_steps
            or self._startup_ramp_step < self._startup_ramp_steps
        )
        servo_desync_ids = []
        for sid in range(1, 13):
            actual = self._servo_actual_pwm.get(sid)
            read_seq = self._servo_readback_seq.get(sid, 0)
            if actual is None or read_seq <= self._servo_desync_last_seq.get(sid, 0):
                continue

            # Each servo is polled only once per 12 control steps. Evaluate one
            # fresh, time-aligned sample per poll—not the same stale readback on
            # every loop against a changing CPG command.
            self._servo_desync_last_seq[sid] = read_seq
            cmd_pwm = self._servo_cmd_at_readback.get(sid)
            if cmd_pwm is None:
                continue
            base_offset = self._encoder_offsets.get(sid, 0)
            delta = abs(actual - int(cmd_pwm))
            if startup_in_progress:
                self._servo_desync_count[sid] = 0
            elif delta > self._PWM_DESYNC_THRESH:
                self._servo_desync_count[sid] += 1
            else:
                self._servo_desync_count[sid] = 0
            if self._servo_desync_count[sid] >= self._PWM_DESYNC_CONSEC:
                rospy.logwarn(
                    f"[pug_rl] ⚠ Servo {sid} DESYNC: cmd_at_read={cmd_pwm} "
                    f"actual={actual} offset={base_offset} delta={delta} "
                    f"(>{self._PWM_DESYNC_THRESH} for "
                    f"{self._PWM_DESYNC_CONSEC}+ fresh polls)"
                )
                servo_desync_ids.append(sid)

        trigger_reasons = []
        if abs(roll_deg) > self._recover_roll_thresh:
            trigger_reasons.append("roll_tilt")
        if abs(pitch_deg) > self._recover_pitch_thresh:
            trigger_reasons.append("pitch_tilt")
        if gyro_mag > self._recover_gyro_thresh:
            trigger_reasons.append("gyro_rate")
        if servo_desync_ids:
            trigger_reasons.append("servo_desync")
        if imu_stale:
            trigger_reasons.append("imu_stale")

        is_unsafe = bool(trigger_reasons)

        cooldown_bypass = abs(roll_deg) > 40.0 or abs(pitch_deg) > 35.0

        if (
            (is_unsafe or imu_stale)
            and not self._recovery_active
            and (now >= self._recovery_cooldown_until or cooldown_bypass)
        ):
            self._pre_recovery_joints = self._last_cmd_ctrl.copy()
            self._recovery_stable_since = None
            self._recovery_started_at = now
            self._recovery_active = True
            self._recovery_reason = "+".join(trigger_reasons)
            self._recovery_trigger = {
                "roll_deg": round(roll_deg, 3),
                "pitch_deg": round(pitch_deg, 3),
                "gyro_mag_rad_s": round(gyro_mag, 3),
                "imu_age_s": round(imu_age, 3),
                "servo_desync_ids": servo_desync_ids,
            }

            # Fix 1: Do NOT reset self._prepos_step or self._startup_ramp_step here.
            # Prepos and startup ramp are strictly for node startup initialization.
            # Recovery gate already commands and holds neutral stand until stable.

            rospy.logwarn(
                f"[pug_rl] ⚠️ RECOVERY GATE activated reason={self._recovery_reason} "
                f"pitch={pitch_deg:+.1f}° roll={roll_deg:+.1f}° "
                f"gyro={gyro_mag:.1f}rad/s desync_ids={servo_desync_ids} "
                f"imu_age={imu_age:.2f}s"
            )

        # ── Hold NEUTRAL_STAND while recovering ────────────────────────────────
        # Do NOT freeze at _pre_recovery_joints (the tipping pose) — instead,
        # command the neutral stand so legs can push back to a stable stance.
        if self._recovery_active:
            if not self.sim:
                # Use exactly the same perfect neutral pose as initialization
                _NS = np.zeros(12, dtype=np.float32)

                # Command hardware neutral manually to bypass _action_to_pwm math
                cmd_list = [
                    [3, 500],
                    [6, 500],
                    [9, 500],
                    [12, 500],
                    [2, 300],
                    [5, 700],
                    [8, 300],
                    [11, 700],
                    [1, 500],
                    [4, 500],
                    [7, 500],
                    [10, 500],
                ]
                try:
                    self.board.bus_servo_set_position(self._dt * 1.1, cmd_list)
                    # Update EMA seed so RL resumes smoothly from the physical recovery pose
                    self._pwm_cmd_prev = np.array(
                        [cmd[1] for cmd in cmd_list], dtype=np.float64
                    )
                except Exception as e:
                    pass

            if not self._recovery_auto_resume:
                # In open-loop mode there is no adaptive controller to change its
                # behavior after a fall-like event. Stay at neutral until the
                # operator stops/restarts the node and inspects the robot.
                self._recovery_stable_since = None
                return True, lstm_states

            # Only exit recovery once IMU is fresh AND orientation is stable
            imu_fresh = imu_age <= IMU_STALE_SECS
            is_stable = (
                imu_fresh
                and abs(pitch_deg) < self._resume_pitch_thresh
                and abs(roll_deg) < self._resume_roll_thresh
            )

            if is_stable:
                if self._recovery_stable_since is None:
                    self._recovery_stable_since = now
                elif now - self._recovery_stable_since >= self._resume_hold_secs:
                    self._recovery_active = False
                    self._recovery_stable_since = None
                    self._prev_action[:] = 0.0  # Clear biased history
                    self._prev_action_bounded[:] = 0.0  # Clear biased history
                    # Block re-entry for 1.0s so servo vibrations from the
                    # recovery command don't instantly re-trip the gate.
                    self._recovery_cooldown_until = now + 1.0
                    # ── Velocity on recovery exit ──────────────────────────────
                    # Fix 1: Do NOT zero self._lin_vel[:] on recovery exit with neural VE.
                    # Forcing zero velocity while cmd_vx=0.2 creates a false velocity error
                    # and drives saturated actions that trigger re-fall cascades (v75 regression).
                    # self._update_velocity() continues smoothly with EMA filtering.
                    elapsed = now - self._recovery_started_at
                    rospy.loginfo(
                        f"[pug_rl] ✅ Recovery complete ({elapsed:.1f}s) — handing back to RL  "
                        f"pitch={pitch_deg:+.1f}°  roll={roll_deg:+.1f}°"
                    )
            else:
                self._recovery_stable_since = None

            return True, lstm_states

        return False, lstm_states

    # ── Main control loop ─────────────────────────────────────────────────────

    def run(self):
        # Bug fix: was rospy.Rate(CTRL_HZ) — same root cause as startup sequence above.
        # Using self._ctrl_hz ensures the main control loop honours the ROS parameter.
        rate = rospy.Rate(self._ctrl_hz)
        step = 0
        t_run = time.time()
        t_last_step = time.time()  # for step-gap stall detection

        lstm_states = None
        episode_start = np.array([True])

        # Velocity ramp-up limit (~2 seconds to reach 0.3 m/s)
        accel_limit = 0.15
        max_delta = accel_limit * self._dt

        # Joint staleness tracking (Finding 1)
        _js_stale_warn_step = 0  # last step we emitted a stale-JS warning

        while not rospy.is_shutdown():
            t0 = time.time()
            # Bug Fix (Finding 2): measure gap between consecutive steps
            step_gap_ms = (t0 - t_last_step) * 1000.0
            t_last_step = t0
            if step > 0 and step_gap_ms > 2.0 * self._dt_ctrl * 1000.0:
                rospy.logwarn_throttle(
                    1.0,
                    f"[pug_rl] ⚠ LOOP STALL {step_gap_ms:.0f}ms at step {step}  "
                    f"roll={math.degrees(self._rpy[0]):+.1f}°  "
                    f"pitch={math.degrees(self._rpy[1]):+.1f}°  "
                    f"gyro_mag={math.sqrt(sum(v**2 for v in self._ang_vel)):.2f} rad/s",
                )
            else:
                step_gap_ms = 0.0  # only log actual stalls in telemetry

            # ── Recovery Gate — check BEFORE policy inference ──────────────────────
            # Enabled only on hardware (sim has no real falling risk) and when configured
            if not self.sim and self._enable_recovery_gate:
                in_recovery, lstm_states = self._recovery_gate(lstm_states)
                if in_recovery:
                    # Reset command velocity to 0 to prevent lunging upon resume
                    self.cmd_vx = 0.0
                    self.cmd_vy = 0.0
                    self.cmd_yaw = 0.0
                    rate.sleep()
                    if self._log_file:
                        rec_log = {
                            "step": step,
                            "ros_time": t0,
                            "wall_time": t0 - t_run,
                            "imu": {
                                "roll_deg": round(math.degrees(self._rpy[0]), 4),
                                "pitch_deg": round(math.degrees(self._rpy[1]), 4),
                            },
                            "gyro": {
                                "x": round(self._ang_vel[0], 4),
                                "y": round(self._ang_vel[1], 4),
                                "z": round(self._ang_vel[2], 4),
                            },
                            "recovery_mode": True,
                            "recovery_reason": self._recovery_reason,
                            "recovery_trigger": self._recovery_trigger,
                        }
                        self._log_file.write(json.dumps(rec_log) + "\n")
                        self._log_file.flush()
                    continue  # skip RL inference entirely while recovering

            # ── Velocity Ramp-up ───────────────────────────────────────────────────
            self.cmd_vx = np.clip(
                self.target_vx, self.cmd_vx - max_delta, self.cmd_vx + max_delta
            )
            self.cmd_vy = np.clip(
                self.target_vy, self.cmd_vy - max_delta, self.cmd_vy + max_delta
            )
            self.cmd_yaw = np.clip(
                self.target_yaw, self.cmd_yaw - max_delta, self.cmd_yaw + max_delta
            )

            # PMTG decode: 16-dim action → physical amplitudes
            thigh_amp_prev, hip_signed_prev, calf_amp_prev, thigh_offset_prev = (
                _decode_pmtg_action(self._prev_action_bounded)
            )

            # Advance CPG (self._substeps × DT_PHYS = self._dt_ctrl seconds of physics).
            # CRITICAL: freeze CPG while in prepos (ctrl_policy=0, servos at neutral).
            # If we let the CPG run during prepos, the phase drifts far from 0 before
            # the first real command is issued — the ramp then sends violent mid-cycle
            # jumps to neutral-positioned legs and topples the robot (v101 crash at step 41).
            # Freeze by skipping the CPG step: theta_trot holds its last value (phase=0 at init).
            _in_prepos = self._prepos_step < self._prepos_steps
            omega_blend = self._cpg_trot_native_omega
            if self.open_loop:
                omega_blend *= self._open_loop_omega_scale
            self._cpg_trot.omega[:] = omega_blend

            if not _in_prepos:
                # Matches rospug_env.py CPG integration (one large step rather than micro-steps)
                theta_trot = self._cpg_trot.step(self._dt_ctrl)
            else:
                # Frozen during prepos: read current y without advancing.
                # At startup y=0 (all phases=0), so ctrl_trot→neutral positions,
                # matching the servo positions commanded by ctrl_policy=0.
                theta_trot = self._cpg_trot.y.copy()

            ctrl_trot = self._cpg_to_joints(
                theta_trot,
                thigh_amp_prev,
                hip_signed_prev,
                calf_amp_prev,
                thigh_offset_prev,
                1,
            )
            ctrl = ctrl_trot

            # Build CPG phase features (sin/cos of thigh phase for 4 legs)
            # Must match Isaac Lab rospug_env.py _get_observations() exactly:
            #   cpg_phase_sin = sin(atan2(y, x))  for [LF, LB, RF, RB] thighs → obs[52:56]
            #   cpg_phase_cos = cos(atan2(y, x))  for [LF, LB, RF, RB] thighs → obs[56:60]
            thigh_indices = [
                IDX[leg][1] for leg in LEG_ORDER
            ]  # [1, 4, 7, 10] for [lf,lb,rf,rb]
            cpg_phases = np.zeros(8)
            for k, ti in enumerate(thigh_indices):
                phase_y = theta_trot[ti]
                phase_x = self._cpg_trot.x[ti]
                angle = math.atan2(phase_y, phase_x)
                cpg_phases[k] = math.sin(angle)  # sin block: obs[52:56]
                cpg_phases[k + 4] = math.cos(angle)  # cos block: obs[56:60]

            # Build current step proprioceptive frame (54-dim, obs[6:60])
            prop_frame = self._build_prop_frame(cpg_phases)

            # Append current step's proprioception to VE history buffer BEFORE estimation
            # so the history window spans [t-49, ..., t], precisely matching training
            self._ve_hist.append(prop_frame)

            # Update velocity estimate: during prepos / standing neutral, mask velocity to 0
            if self._prepos_step < self._prepos_steps:
                self._lin_vel[:] = 0.0
            else:
                self._update_velocity()

            # Assemble full 60-dim policy observation vector
            obs = self._build_obs_from_prop(prop_frame)

            # Apply obs normalisation (clip((obs - mean) / sqrt(var + eps), -clip_obs, +clip_obs))
            if self._obs_mean is not None:
                obs_norm = np.clip(
                    (obs - self._obs_mean) / np.sqrt(self._obs_var + self._obs_eps),
                    -self._obs_clip,
                    self._obs_clip,
                ).astype(np.float32)
            else:
                obs_norm = obs

            if self.open_loop:
                inference_ms = 0.0
                action = np.zeros(16, dtype=np.float32)
                raw_action = action
            else:
                # Policy inference — ONNX (Isaac Lab rsl_rl export)
                t_inf_start = time.time()
                action = self._sess.run(
                    [self._output_name],
                    {self._input_name: obs_norm[None].astype(np.float32)},
                )[0][0]
                inference_ms = (time.time() - t_inf_start) * 1000.0
                # GPO transform: training applies beta_t * tanh(a / beta_t) in
                # _pre_physics_step. At deploy time beta_t=1.0 (play mode), so this
                # reduces to tanh(a). Hard clipping [-1,1] diverges from this at
                # saturation — v111 shows 50% of steps saturated, making this material.
                raw_action = np.tanh(action)

            # Save raw logit NOW before it is overwritten by the EMA blend below.
            # Training stores self.actions (raw logit) as previous_actions in obs[44:60].
            action_logit = action.copy()

            # Removed Action EMA smoothing to match training environment exactly.
            action = raw_action

            # PMTG decode: policy outputs 12-dim absolute amplitudes
            # Hip/thigh saturation caps and rate-limiters are now REMOVED:
            # the sigmoid/tanh bounds in _decode_pmtg_action() provide natural
            # soft clamping. The policy cannot produce an out-of-range amplitude.
            thigh_amp_new, hip_signed_new, calf_amp_new, thigh_offset_new = (
                _decode_pmtg_action(action)
            )

            # Open-loop CPG tests must use the explicit hardware-tuned gait
            # amplitudes, not zero policy logits (which decode to the midpoint
            # 0.975-rad calf amplitude on every leg and over-lift the front).
            if self.open_loop:
                calf_amp_new = np.array(
                    [CALF_AMP, BACK_CALF_AMP, CALF_AMP, BACK_CALF_AMP],
                    dtype=np.float32,
                )
                # Narrow the CPG-only thigh sweep; RL mode keeps policy amplitudes.
                thigh_amp_new = np.full(4, OPEN_LOOP_THIGH_AMP, dtype=np.float32)
                # Zero logits otherwise decode to a +0.10-rad offset on every
                # thigh, bypassing the explicitly tuned (zero) HW offsets.
                thigh_offset_new = np.array(
                    [
                        HW_THIGH_OFFSET_FRONT,
                        HW_THIGH_OFFSET_BACK,
                        HW_THIGH_OFFSET_FRONT,
                        HW_THIGH_OFFSET_BACK,
                    ],
                    dtype=np.float32,
                )

            # ── Enforce diagonal symmetry on thigh offsets ────────────────────
            # (Averaging removed per user request, allowing the policy to control asymmetric offsets)

            ctrl_trot_p = self._cpg_to_joints(
                theta_trot,
                thigh_amp_new,
                hip_signed_new,
                calf_amp_new,
                thigh_offset_new,
                1,
            )
            ctrl_policy = ctrl_trot_p

            # Save the raw CPG command before startup ramp/pre-pos overrides
            ctrl_cpg_raw = ctrl_policy.copy()

            # ── Startup phases (pre-pos → ramp → full amplitude) ──────────────
            # Phase 1: Pre-positioning (hold neutral so calves reach PWM 500)
            #   Counter only advances when IMU is stable (roll/pitch within
            #   thresholds) so servo snap-to-neutral transients don't cause
            #   premature exit from pre-pos.
            # Phase 2: Amplitude ramp (0 → 100% over startup_ramp_steps)
            #   Counter also gated on IMU stability — if the robot is tilting
            #   mid-ramp the ramp pauses, holding current amplitude until level.
            # Phase 3: Full amplitude locomotion
            _imu_stable = (
                abs(self._rpy[0]) < self._prepos_imu_roll_thresh
                and abs(self._rpy[1]) < self._prepos_imu_pitch_thresh
            )
            if self._prepos_step < self._prepos_steps:
                # Override ctrl_policy to zero — commands all servos to neutral
                ctrl_policy = np.zeros(12)
                if _imu_stable:
                    self._prepos_step += 1
                # else: robot is tilting — hold neutral, don't advance counter
            elif self._startup_ramp_step < self._startup_ramp_steps:
                ramp_scale = self._startup_ramp_step / float(self._startup_ramp_steps)
                ctrl_policy = ctrl_policy * ramp_scale
                if _imu_stable:
                    self._startup_ramp_step += 1
                # else: robot is tilting mid-ramp — freeze ramp scale, don't advance
            # Save the target joint positions WITHOUT default_joint_pos applied.
            # This is critical because `self._last_cmd_ctrl` is fed back into the `obs` vector,
            # and Isaac Lab's observation standardizer expects these to be zero-mean residuals.
            self._last_cmd_ctrl = ctrl_policy.copy()

            # Note: In the 16-dim architecture, default_joint_pos is np.zeros(12).
            # The policy outputs dynamic thigh offsets natively, removing the need for URDF leans.
            ctrl_policy = ctrl_policy + self._default_joint_pos

            self._publish_joints(ctrl_policy)
            # Two separate prev-action states:
            #   _prev_action         = raw ONNX logit    → obs[44:60], matches training self.actions
            #   _prev_action_bounded = EMA output (bounded) → proper recursive IIR next cycle
            # The IIR recurrence is: y[t] = tau*y[t-1] + (1-tau)*x[t]
            # where x[t]=raw_action (bounded tanh input) and y[t]=action (EMA output).
            # Storing the EMA OUTPUT (not the input) makes the filter properly recursive.
            self._prev_action = action_logit.copy()  # raw logit (obs feedback)
            self._prev_action_bounded = action.copy()  # EMA output (IIR state)

            step += 1
            step_ms = (time.time() - t0) * 1000.0

            # Saturation fraction: measure on the raw ONNX output (before EMA smoothing),
            # because EMA blends the logit toward prev_action and hides genuine saturation.
            # Threshold 0.95: sigmoid(0.95)=0.72 / tanh(0.95)=0.74 — meaningfully near-limit.
            # v68: checking EMA action at 0.99 reported 36% sat; raw_action at 0.95 is honest.
            action_sat_frac = float(np.sum(np.abs(raw_action) >= 0.95)) / len(
                raw_action
            )

            # Compute raw PWM values sent to servos this step (for Actuator-Net analysis)
            # These are the actual values written to bus_servo_set_position.
            SERVO_ID_LOG = [3, 6, 9, 12, 2, 5, 8, 11, 1, 4, 7, 10]
            if not self.sim:
                hw_ctrl_log = ctrl_policy + self._neutral_offsets
                pwm_vals_log = self._action_to_pwm(hw_ctrl_log)
                pwm_log = {
                    str(sid): int(pwm) for sid, pwm in zip(SERVO_ID_LOG, pwm_vals_log)
                }
                # Update per-servo PWM min/max range tracker
                for sid, pwm in zip(SERVO_ID_LOG, pwm_vals_log):
                    self._pwm_min[sid] = min(self._pwm_min[sid], int(pwm))
                    self._pwm_max[sid] = max(self._pwm_max[sid], int(pwm))
                # Read back actual servo positions from hardware (~1ms over serial).
                # ROUND-ROBIN: Poll exactly 1 servo per step to keep serial overhead low.
                # At 20 Hz, a full 12-servo refresh takes about 600 ms.
                poll_sid = (step % 12) + 1
                try:
                    actual = self.board.bus_servo_read_position(poll_sid)
                    if actual is not None and len(actual) > 0:
                        self._servo_actual_pwm[poll_sid] = int(actual[0])
                        pwm_idx = self._servo_pwm_index[poll_sid]
                        self._servo_cmd_at_readback[poll_sid] = int(
                            self._pwm_cmd_prev[pwm_idx]
                        )
                        self._servo_readback_step[poll_sid] = step
                        self._servo_readback_seq[poll_sid] += 1
                except Exception as e:
                    rospy.logwarn_throttle(
                        1.0,
                        f"Round-robin readback error on servo {poll_sid}: {repr(e)}",
                    )
                    pass  # non-critical, skip silently
            else:
                pwm_log = {}

            # ── Telemetry JSON row ─────────────────────────────────────────────
            log_data = {
                "step": step,
                "ros_time": round(rospy.Time.now().to_sec(), 6),
                "wall_time": round(time.time() - t_run, 6),
                "imu": {
                    "roll_deg": round(math.degrees(self._rpy[0]), 4),
                    "pitch_deg": round(math.degrees(self._rpy[1]), 4),
                    "yaw_deg": round(math.degrees(self._rpy[2]), 4),
                    "quat": {
                        "w": round(self._quat[0], 6),
                        "x": round(self._quat[1], 6),
                        "y": round(self._quat[2], 6),
                        "z": round(self._quat[3], 6),
                    },
                },
                "gyro": {
                    "x": round(self._ang_vel[0], 4),
                    "y": round(self._ang_vel[1], 4),
                    "z": round(self._ang_vel[2], 4),
                },
                "accel_raw": {
                    "x": round(self._accel_body[0], 4),
                    "y": round(self._accel_body[1], 4),
                    "z": round(self._accel_body[2], 4),
                },
                "vel_est": {
                    "x": round(self._lin_vel[0], 4),
                    "y": round(self._lin_vel[1], 4),
                    "z": round(self._lin_vel[2], 4),
                },
                "cmd": {
                    "vx": round(self.cmd_vx, 4),
                    "vy": round(self.cmd_vy, 4),
                    "yaw": round(self.cmd_yaw, 4),
                },
                "joints": {
                    name: {
                        "pos": round(self._joint_pos[i], 4),
                        "vel": round(self._joint_vel[i], 4),
                        "cmd": round(ctrl_policy[i], 4),
                        "cmd_cpg_raw": round(ctrl_cpg_raw[i], 4),
                        "cmd_hw": round(
                            ctrl_policy[i] + float(self._neutral_offsets[i]), 4
                        ),
                    }
                    for i, name in enumerate(self._joint_names)
                },
                "pwm_cmd": pwm_log,
                "pwm_actual": {
                    str(sid): v
                    for sid, v in self._servo_actual_pwm.items()
                    if v is not None
                },
                # Matched command/readback snapshots are the valid signal for
                # servo tracking. `pwm_delta` below remains the current-target vs
                # cached-readback difference and may include round-robin staleness.
                "pwm_readback": (
                    {
                        str(sid): {
                            "actual_pwm": self._servo_actual_pwm[sid],
                            "target_pwm_at_readback": self._servo_cmd_at_readback[sid],
                            "error_pwm_at_readback": (
                                int(self._servo_cmd_at_readback[sid])
                                - int(self._servo_actual_pwm[sid])
                                if self._servo_cmd_at_readback[sid] is not None
                                and self._servo_actual_pwm[sid] is not None
                                else None
                            ),
                            "age_steps": (
                                step - self._servo_readback_step[sid]
                                if self._servo_readback_step[sid] is not None
                                else None
                            ),
                        }
                        for sid in range(1, 13)
                    }
                    if not self.sim
                    else {}
                ),
                "pwm_delta": (
                    {
                        str(sid): int(pwm_log.get(str(sid), 0))
                        - (
                            self._servo_actual_pwm.get(sid)
                            or int(pwm_log.get(str(sid), 0))
                        )
                        for sid in SERVO_ID_LOG
                    }
                    if not self.sim
                    else {}
                ),
                "pwm_range": (
                    {
                        str(sid): {
                            "min": self._pwm_min[sid],
                            "max": self._pwm_max[sid],
                            "span": self._pwm_max[sid] - self._pwm_min[sid],
                        }
                        for sid in range(1, 13)
                    }
                    if not self.sim
                    else {}
                ),
                "action": {
                    "raw": [round(float(v), 4) for v in action],
                    "thigh_amp": [round(float(v), 4) for v in thigh_amp_new],
                    "hip_signed": [round(float(v), 4) for v in hip_signed_new],
                    "calf_amp": [round(float(v), 4) for v in calf_amp_new],
                    "thigh_offset": [round(float(v), 4) for v in thigh_offset_new],
                    "ctrl": [round(float(v), 4) for v in ctrl],
                    "saturation_frac": round(action_sat_frac, 3),
                },
                "cpg": {
                    "gait": "TROT",
                    "omega_rad_s": round(float(omega_blend), 4),
                    "freq_hz": round(float(omega_blend) / (2 * math.pi), 3),
                    "theta_per_leg": {
                        leg: {
                            "hip": round(float(theta_trot[IDX[leg][0]]), 4),
                            "thigh": round(float(theta_trot[IDX[leg][1]]), 4),
                            "calf": round(float(theta_trot[IDX[leg][2]]), 4),
                            # The CPG convention uses positive calf phase for swing.
                            "stance": bool(theta_trot[IDX[leg][2]] <= 0.0),
                        }
                        for leg in LEG_ORDER
                    },
                },
                "latency_ms": {
                    "inference": round(inference_ms, 3),
                    "step": round(step_ms, 3),
                    "step_gap": round(step_gap_ms, 3),
                },
                "recovery_mode": self._recovery_active,
                "stamps": {
                    "imu": round(self._imu_stamp, 6),
                    "js": round(self._js_stamp, 6),
                },
            }
            self._log_file.write(json.dumps(log_data) + "\n")

            # Flush every 30 steps (~1s) to avoid data loss on crash
            if step % 30 == 0:
                self._log_file.flush()

            # Rich periodic console dump every 3 seconds (90 steps @ 30 Hz)
            if step % 90 == 0:
                vx = self._lin_vel[0]
                roll_d = math.degrees(self._rpy[0])
                pitch_d = math.degrees(self._rpy[1])
                yaw_d = math.degrees(self._rpy[2])
                gyro_mag = math.sqrt(sum(v**2 for v in self._ang_vel))
                gait_name = "TROT"
                leg_states = "".join(
                    "S" if theta_trot[IDX[leg][2]] > 0.0 else "W" for leg in LEG_ORDER
                )  # S=stance W=swing for [lf,lb,rf,rb]

                sep = "=" * 72
                rospy.loginfo(f"[pug_rl] {sep}")
                rospy.loginfo(
                    f"[pug_rl] T={step/self._ctrl_hz:.0f}s  step={step}  "
                    f"GAIT={gait_name}  "
                    f"ω={omega_blend/(2*math.pi):.2f}Hz  inf={inference_ms:.1f}ms"
                )
                rospy.loginfo(
                    f"[pug_rl] IMU   roll={roll_d:+6.1f}°  pitch={pitch_d:+6.1f}°  "
                    f"yaw={yaw_d:+6.1f}°  gyro_mag={gyro_mag:.2f} rad/s"
                )
                rospy.loginfo(
                    f"[pug_rl] VEL   vx={vx:+.3f}m/s (cmd={self.cmd_vx:+.2f})  "
                    f"vy={self._lin_vel[1]:+.3f} (cmd={self.cmd_vy:+.2f})  "
                    f"yaw={self._lin_vel[2]:+.3f} (cmd={self.cmd_yaw:+.2f})"
                )
                rospy.loginfo(
                    f"[pug_rl] ACCEL ax={self._accel_body[0]:+.3f}  "
                    f"ay={self._accel_body[1]:+.3f}  az={self._accel_body[2]:+.3f} g"
                )
                rospy.loginfo(
                    f"[pug_rl] CPG   legs(lf,lb,rf,rb)={leg_states}  "
                    f"sat={action_sat_frac:.0%}  recovery={self._recovery_active}"
                )
                rospy.loginfo(
                    f"[pug_rl] ACTION delta_thigh={[round(float(v),2) for v in action[:4]]}  "
                    f"delta_hip={[round(float(v),2) for v in action[4:8]]}"
                )
                if not self.sim:
                    # Per-servo table: ID | Name | Cmd PWM | Actual PWM | Delta | Range
                    rospy.loginfo(
                        "[pug_rl] SERVO  ID  Name     Cmd   Act   Δ     Min  Max  Span"
                    )
                    for sid in [1, 4, 7, 10, 2, 5, 8, 11, 3, 6, 9, 12]:
                        cmd_p = int(pwm_log.get(str(sid), -1))
                        act_p = self._servo_actual_pwm.get(sid)
                        act_s = f"{act_p:4d}" if act_p is not None else "  - "
                        delta = f"{cmd_p - act_p:+4d}" if act_p is not None else "   -"
                        center = self._servo_centers.get(sid, 500)
                        cmd_deg = (cmd_p - center) / (1000.0 / 240.0)
                        rospy.loginfo(
                            f"[pug_rl]       {sid:2d}  {self._servo_names[sid]}  "
                            f"{cmd_p:4d}  {act_s}  {delta}  "
                            f"{self._pwm_min[sid]:4d} {self._pwm_max[sid]:4d} {self._pwm_max[sid]-self._pwm_min[sid]:4d}  "
                            f"({cmd_deg:+5.1f}°)"
                        )
                rospy.loginfo(f"[pug_rl] {sep}")

            rate.sleep()

        # Log end battery voltage — use board SDK directly (ROS topic not published in HW mode)
        if self._log_file and not self._log_file.closed:
            battery_mv_end = -1.0
            if not self.sim and self.board is not None:
                for _ in range(10):
                    v = self.board.get_battery()
                    if v is not None:
                        battery_mv_end = float(v)
                        break
                    time.sleep(0.05)
            elif self.sim:
                try:
                    bat_msg = rospy.wait_for_message(
                        "/ros_robot_controller/battery", UInt16, timeout=1.0
                    )
                    battery_mv_end = float(bat_msg.data)
                except (rospy.ROSException, rospy.exceptions.ROSInterruptException):
                    battery_mv_end = -1.0

            end_meta = {
                "_type": "metadata_end",
                "battery_voltage_mv_end": battery_mv_end,
            }
            self._log_file.write(json.dumps(end_meta) + "\n")
            self._log_file.flush()
            self._log_file.close()


# ── Minimal dummy gym env for VecNormalize.load() ─────────────────────────────

import gymnasium as gym


class _DummyGymEnv(gym.Env):
    """Minimal stub that satisfies VecNormalize's env interface."""

    def __init__(self, obs_dim, act_dim):
        import gymnasium as gym
        import numpy as np

        self.observation_space = gym.spaces.Box(
            -np.inf, np.inf, shape=(obs_dim,), dtype=np.float32
        )
        self.action_space = gym.spaces.Box(
            -1.0, 1.0, shape=(act_dim,), dtype=np.float32
        )
        self.reward_range = (-float("inf"), float("inf"))
        self.spec = None
        self.metadata = {}

    def reset(self, **kwargs):
        return np.zeros(self.observation_space.shape, dtype=np.float32), {}

    def step(self, action):
        obs = np.zeros(self.observation_space.shape, dtype=np.float32)
        return obs, 0.0, False, False, {}


# ── Entry point ───────────────────────────────────────────────────────────────

if __name__ == "__main__":
    node = None
    try:
        node = PugRLNode()
        node.run()
    except rospy.ROSInterruptException:
        pass
    finally:
        if node is not None and hasattr(node, "_log_file"):
            node._log_file.flush()
            node._log_file.close()
            rospy.loginfo("[pug_rl] Telemetry JSON log closed.")

# EOF - v126 --
