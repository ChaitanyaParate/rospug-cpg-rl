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
import hashlib
import platform
import subprocess
import threading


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
PMTG_THIGH_OFFSET_MAX = 0.20  # rad (11.46 deg) — matches simulation bounds.
PMTG_HIP_AMP_MAX = 0.20  # rad  (signed: tanh output range)
PMTG_CALF_AMP_MIN = 0.38  # rad; must match rospug_env_cfg.py (0.38)
PMTG_CALF_STANCE_AMP_MAX = 0.35  # rad; must match rospug_env_cfg.py
PMTG_CALF_STANCE_CTRL_LIMIT = 0.20  # rad; must match rospug_env_cfg.py
PMTG_CALF_SWING_CTRL_LIMIT_FRONT = 0.38  # rad; must match rospug_env_cfg.py
PMTG_CALF_SWING_CTRL_LIMIT_REAR = 0.32  # rad; must match rospug_env_cfg.py
# Policy amplitude bounds match Isaac Lab. Stance and swing command clamps below
# independently limit the physical trajectory; do not conflate amplitude bounds
# with per-step joint command limits.
PMTG_CALF_AMP_MAX_FRONT = 0.55  # rad (lf/rf) — matches rospug_env_cfg.py
PMTG_CALF_AMP_MAX_REAR = 0.45  # rad (lb/rb) — matches rospug_env_cfg.py

# ── Analytical CPG Differential Steering & Lateral Crabbing Prior (Stage 1) ──
# Tuned for hardware floor friction while preserving policy observation contract:
CPG_NOM_VX = 0.20
CPG_K_YAW_THIGH = 0.20
CPG_K_YAW_HIP = 0.14
CPG_K_CRAB_HIP = 1.50


def _decode_pmtg_action(action: np.ndarray):
    """Decode the 16-dim PMTG policy output into four per-leg parameter arrays.

    action[0:4]  = thigh_amp logits  → sigmoid → [THIGH_MIN, THIGH_MAX]
    action[4:8]  = hip_signed logits → tanh    → [-HIP_MAX,  +HIP_MAX]
    action[8:12] = calf_amp logits   → sigmoid → [CALF_MIN,  CALF_MAX_FRONT/REAR]
    action[12:16] = thigh_offset     → sigmoid → [0, THIGH_OFFSET_MAX]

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
from sensor_msgs.msg import JointState, Imu, LaserScan
from geometry_msgs.msg import Twist

# Locate the ros_robot_controller SDK by searching upward from the script
# directory. Works regardless of workspace name or driver package location.
import glob as _glob


def _read_text_file(path):
    """Read a sysfs/procfs text value without making logging a hard dependency."""
    try:
        with open(path, "r") as stream:
            return stream.read().strip()
    except (IOError, OSError):
        return None


def _collect_runtime_health(include_power_mode=False):
    """Collect optional Linux/Jetson diagnostics; unavailable fields stay null."""
    health = {
        "thermal_c": {},
        "clocks_khz": {},
        "governors": {},
        "load_average": _read_text_file("/proc/loadavg"),
        "memory_available_kb": None,
    }
    meminfo = _read_text_file("/proc/meminfo")
    if meminfo:
        for line in meminfo.splitlines():
            if line.startswith("MemAvailable:"):
                try:
                    health["memory_available_kb"] = int(line.split()[1])
                except (IndexError, ValueError):
                    pass
                break

    for zone_path in _glob.glob("/sys/class/thermal/thermal_zone*"):
        zone_name = os.path.basename(zone_path)
        zone_type = _read_text_file(os.path.join(zone_path, "type")) or zone_name
        raw_temp = _read_text_file(os.path.join(zone_path, "temp"))
        try:
            temp = float(raw_temp)
            health["thermal_c"][zone_type] = round(
                temp / 1000.0 if abs(temp) > 1000.0 else temp, 2
            )
        except (TypeError, ValueError):
            health["thermal_c"][zone_type] = None

    for cpu_path in _glob.glob("/sys/devices/system/cpu/cpu[0-9]*/cpufreq"):
        cpu_name = os.path.basename(os.path.dirname(cpu_path))
        raw_freq = _read_text_file(os.path.join(cpu_path, "scaling_cur_freq"))
        raw_governor = _read_text_file(os.path.join(cpu_path, "scaling_governor"))
        try:
            health["clocks_khz"][cpu_name] = int(raw_freq) if raw_freq else None
        except ValueError:
            health["clocks_khz"][cpu_name] = None
        if raw_governor:
            health["governors"][cpu_name] = raw_governor

    devfreq_paths = set(
        _glob.glob("/sys/class/devfreq/*") + _glob.glob("/sys/devices/*/devfreq/*")
    )
    for devfreq_path in sorted(devfreq_paths):
        device_name = os.path.basename(devfreq_path)
        raw_freq = _read_text_file(os.path.join(devfreq_path, "cur_freq"))
        if raw_freq:
            try:
                health["clocks_khz"][device_name] = int(raw_freq) // 1000
            except ValueError:
                health["clocks_khz"][device_name] = None

    if include_power_mode:
        try:
            result = subprocess.run(
                ["nvpmodel", "-q"],
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                universal_newlines=True,
                timeout=1.0,
                check=False,
            )
            health["nvpmodel_query"] = result.stdout.strip() or None
            health["nvpmodel_returncode"] = result.returncode
        except (OSError, subprocess.SubprocessError) as exc:
            health["nvpmodel_query"] = None
            health["nvpmodel_error"] = str(exc)

    return health


def _file_identity(path):
    """Return enough identity data to distinguish changed model/config files."""
    if not path or not os.path.isfile(path):
        return None
    try:
        stat_result = os.stat(path)
        digest = hashlib.sha256()
        with open(path, "rb") as stream:
            for chunk in iter(lambda: stream.read(1024 * 1024), b""):
                digest.update(chunk)
        return {
            "path": os.path.abspath(path),
            "size_bytes": stat_result.st_size,
            "mtime_unix_s": stat_result.st_mtime,
            "sha256": digest.hexdigest(),
        }
    except (IOError, OSError):
        return {"path": os.path.abspath(path), "identity_error": "unreadable"}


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
K_ROLL = 0.35  # Roll compensation gain: counter-torque against lateral tipping (aligned with rospug_env_cfg.py pmtg_roll_comp_gain=0.35)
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
    elif leg in ("FR", "BR"):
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
    elif leg in ("FR", "BR"):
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

# Artifact Contract Dimensions (must match Isaac Lab rospug_env.py & ARTIFACT_CONTRACT.md)
POLICY_OBS_DIM = 60  # 60-dim actor input
POLICY_ACT_DIM = 16  # 16-dim action output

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


# ── Experimental Arm & Observer Specifications (RSS 2027 Phase 2/3) ────────────
ARM_DEFS = {
    "arm1": {
        "name": "arm1_nominal_baseline",
        "desc": "Nominal Baseline Control (legacy 16.5-40ms delay, 1st-order obs)",
        "default_obs": "nominal_1st_order",
    },
    "arm3": {
        "name": "arm3_matched_plant_nominal_obs",
        "desc": "Matched Plant Delay Only (50ms delay, 1st-order obs)",
        "default_obs": "nominal_1st_order",
    },
    "arm4": {
        "name": "arm4_fully_matched_treatment",
        "desc": "Fully Matched Treatment (50ms delay, calibrated 2nd-order obs)",
        "default_obs": "calibrated_2nd_order",
    },
    "arm5": {
        "name": "arm5_broad_delay_randomized",
        "desc": "Broad Delay Domain Randomization (20-80ms delay, 1st-order obs)",
        "default_obs": "nominal_1st_order",
    },
    "arm2": {
        "name": "arm2_observer_ablation",
        "desc": "Observer Ablation (nominal delay, calibrated 2nd-order obs)",
        "default_obs": "calibrated_2nd_order",
    },
}

ARM_ALIASES = {
    "1": "arm1",
    "arm1": "arm1",
    "3": "arm3",
    "arm3": "arm3",
    "4": "arm4",
    "arm4": "arm4",
    "5": "arm5",
    "arm5": "arm5",
    "2": "arm2",
    "arm2": "arm2",
}


def _prompt_user(prompt_str, default_val=""):
    """Robustly prompts for user input via /dev/tty or sys.stdin, falling back to default."""
    try:
        if os.isatty(sys.stdin.fileno()):
            sys.stdout.write(prompt_str)
            sys.stdout.flush()
            res = sys.stdin.readline().strip()
            return res if res else default_val
        elif os.path.exists("/dev/tty"):
            with open("/dev/tty", "w") as tty_out, open("/dev/tty", "r") as tty_in:
                tty_out.write(prompt_str)
                tty_out.flush()
                res = tty_in.readline().strip()
                return res if res else default_val
    except Exception as e:
        rospy.logwarn(
            f"[pug_rl] Could not prompt via terminal ({e}). Using default: {default_val}"
        )
    return default_val


class PugRLNode:
    """ROS node that runs the trained PPO policy and drives the Gazebo robot."""

    def __init__(self):
        rospy.init_node("pug_rl_node", anonymous=False)

        # ── Parameters ────────────────────────────────────────────────────────
        self.model_path = rospy.get_param("~model_path")
        self.ve_model_path = rospy.get_param(
            "~ve_model_path",
            "/home/hiwonder/pug/src/pug_bringup/scripts/exported/ve_best_scripted.onnx",
        )
        self.use_learned_ve = bool(rospy.get_param("~use_learned_ve", False))
        self.target_vx = float(rospy.get_param("~cmd_vx", 0.2))
        self.target_vy = float(rospy.get_param("~cmd_vy", 0.0))
        self.target_yaw = float(rospy.get_param("~cmd_yaw", 0.0))
        self.cmd_vx = 0.0
        self.cmd_vy = 0.0
        self.cmd_yaw = 0.0
        self.use_dynamic_cmd_vel = bool(rospy.get_param("~use_dynamic_cmd_vel", False))
        self.cmd_vel_timeout = float(rospy.get_param("~cmd_vel_timeout", 1.0))
        self._last_cmd_vel_time = time.time()
        self._ctrl_hz = int(rospy.get_param("~ctrl_hz", 20))
        self._dt_ctrl = 1.0 / self._ctrl_hz
        self._substeps = int(self._dt_ctrl / DT_PHYS)
        ctrl_hz = self._ctrl_hz  # local alias for readability below
        self.recurrent = rospy.get_param("~recurrent", False)
        self.sim = rospy.get_param("~sim", False)
        self.open_loop = rospy.get_param("~open_loop", False)
        self.open_loop_gait = rospy.get_param("~open_loop_gait", "trot")

        # CPG cadence configuration:
        # Default trot_period_s: 1.25s (0.80 Hz cadence, 10 steps swing at 20 Hz / 500ms),
        # matching model_1800.pt training parameters and preventing phase-lag stumbling.
        self._trot_period_s = float(rospy.get_param("~trot_period_s", 1.25))
        if not 0.20 <= self._trot_period_s <= 3.0:
            raise ValueError("~trot_period_s must be within [0.20, 3.0] seconds")

        # Trot duty factor: 0.60 yields exactly 50ms (1 control step @ 20 Hz)
        # of 4-leg ground contact overlap at each diagonal transition.
        self._trot_duty_factor = float(rospy.get_param("~trot_duty_factor", 0.60))
        if not 0.50 <= self._trot_duty_factor <= 0.85:
            raise ValueError("~trot_duty_factor must be within [0.50, 0.85]")
        # Rear duty factor: defaults to 0.60 matching the front legs and training CPG.
        self._rear_trot_duty_factor = float(
            rospy.get_param("~rear_trot_duty_factor", 0.60)
        )
        if not 0.50 <= self._rear_trot_duty_factor <= 0.85:
            raise ValueError("~rear_trot_duty_factor must be within [0.50, 0.85]")

        # Smooth per-pair calf amplitude scaling preserves the sinusoidal trajectory
        # without square-wave plateau slamming (front lower than rear to avoid
        # nose-high lift and touchdown impact spikes).
        self._calf_scale_front = float(
            rospy.get_param("~calf_scale_front", 0.58)
        )
        if not 0.10 <= self._calf_scale_front <= 1.50:
            raise ValueError("~calf_scale_front must be within [0.10, 1.50]")
        self._calf_scale_rear = float(
            rospy.get_param("~calf_scale_rear", 0.80)
        )
        if not 0.10 <= self._calf_scale_rear <= 1.50:
            raise ValueError("~calf_scale_rear must be within [0.10, 1.50]")

        # Calf swing and stance control limits (default to training bounds so scaled
        # trajectories remain smooth and unclipped).
        self._calf_swing_limit_front = float(
            rospy.get_param("~calf_swing_limit_front", PMTG_CALF_SWING_CTRL_LIMIT_FRONT)
        )
        self._calf_swing_limit_rear = float(
            rospy.get_param("~calf_swing_limit_rear", PMTG_CALF_SWING_CTRL_LIMIT_REAR)
        )
        self._calf_stance_limit_front = float(
            rospy.get_param("~calf_stance_limit_front", PMTG_CALF_STANCE_CTRL_LIMIT)
        )
        if not 0.0 <= self._calf_stance_limit_front <= PMTG_CALF_STANCE_CTRL_LIMIT:
            raise ValueError("~calf_stance_limit_front must be within [0.0, 0.20]")
        self._calf_stance_limit_rear = float(
            rospy.get_param("~calf_stance_limit_rear", PMTG_CALF_STANCE_CTRL_LIMIT)
        )
        if not 0.0 <= self._calf_stance_limit_rear <= PMTG_CALF_STANCE_CTRL_LIMIT:
            raise ValueError("~calf_stance_limit_rear must be within [0.0, 0.20]")
        # Stance PWM margin around 500 neutral (default 5.0 -> [495, 505] stance clamp
        # matching v152-v161 stability; prevents stance over-extension roll/pitch collapse).
        self._calf_stance_pwm_margin = float(
            rospy.get_param("~calf_stance_pwm_margin", 5.0)
        )
        if not 0.0 <= self._calf_stance_pwm_margin <= 200.0:
            raise ValueError("~calf_stance_pwm_margin must be within [0.0, 200.0]")
        # Exponential displacement warp around neutral (0.0 rad) for calves:
        # 0.0 = disabled (baseline sine); >0 slows motion near neutral and speeds up
        # at larger excursions without changing CPG period or phase alignment.
        self._calf_excursion_warp = float(
            rospy.get_param("~calf_excursion_warp", 0.0)
        )
        if not 0.0 <= self._calf_excursion_warp <= 5.0:
            raise ValueError("~calf_excursion_warp must be within [0.0, 5.0]")
        self._calf_excursion_warp_mode = (
            str(rospy.get_param("~calf_excursion_warp_mode", "symmetric"))
            .strip()
            .lower()
        )
        if self._calf_excursion_warp_mode not in ("symmetric", "return_only"):
            raise ValueError(
                "~calf_excursion_warp_mode must be 'symmetric' or 'return_only'"
            )
        # Smooth C-infinity gait phase warp preserving the exact trot period:
        # 0.0 = uniform phase; >0 speeds up swing (1 + alpha) and extends
        # simultaneous 4-leg ground support (u_eff = u + alpha * sin(u)).
        self._cpg_swing_phase_warp = float(
            rospy.get_param("~cpg_swing_phase_warp", 0.40)
        )
        if not 0.0 <= self._cpg_swing_phase_warp <= 0.75:
            raise ValueError("~cpg_swing_phase_warp must be within [0.0, 0.75]")
        # Extra calf phase lead beyond the nominal 90 deg thigh-calf coupling:
        # >0 deg lifts the calf earlier at swing onset so feet clear 500 PWM as
        # the thigh begins sweeping forward.
        self._calf_extra_lead_deg = float(
            rospy.get_param("~calf_extra_lead_deg", 12.0)
        )
        if not -30.0 <= self._calf_extra_lead_deg <= 45.0:
            raise ValueError("~calf_extra_lead_deg must be within [-30.0, 45.0]")
        # Rear CPG phase lag behind the front pair (deg, positive = rear lags front):
        # breaks synchronous 2-leg swing transitions, widens >=3-leg support overlap,
        # and reduces nose-up tail squat without inducing knee ground strikes.
        self._rear_cpg_phase_lag_deg = float(
            rospy.get_param("~rear_cpg_phase_lag_deg", 27.0)
        )
        if not -45.0 <= self._rear_cpg_phase_lag_deg <= 60.0:
            raise ValueError("~rear_cpg_phase_lag_deg must be within [-45.0, 60.0]")
        # Per-pair thigh neutral trims (rad, hardware sign: negative = sweep leg
        # rearward): offsets positive policy thigh_offset to raise rear four-bar
        # knees and pull the stance support polygon aft toward the rear CoM.
        self._thigh_offset_trim_front = float(
            rospy.get_param("~thigh_offset_trim_front", -0.05)
        )
        if not -0.30 <= self._thigh_offset_trim_front <= 0.30:
            raise ValueError("~thigh_offset_trim_front must be within [-0.30, 0.30]")
        self._thigh_offset_trim_rear = float(
            rospy.get_param("~thigh_offset_trim_rear", -0.10)
        )
        if not -0.30 <= self._thigh_offset_trim_rear <= 0.30:
            raise ValueError("~thigh_offset_trim_rear must be within [-0.30, 0.30]")
        # Optional shifted calf neutrals (PWM offset around 500; 0.0 keeps 500 neutral).
        self._calf_neutral_shift_front_pwm = float(
            rospy.get_param("~calf_neutral_shift_front_pwm", 0.0)
        )
        if not 0.0 <= self._calf_neutral_shift_front_pwm <= 50.0:
            raise ValueError("~calf_neutral_shift_front_pwm must be within [0.0, 50.0]")
        self._calf_neutral_shift_rear_pwm = float(
            rospy.get_param("~calf_neutral_shift_rear_pwm", 0.0)
        )
        if not 0.0 <= self._calf_neutral_shift_rear_pwm <= 50.0:
            raise ValueError("~calf_neutral_shift_rear_pwm must be within [0.0, 50.0]")
        self._calf_neutral_pwm = {
            "FR": 500.0 - self._calf_neutral_shift_front_pwm,
            "FL": 500.0 + self._calf_neutral_shift_front_pwm,
            "BR": 500.0 + self._calf_neutral_shift_rear_pwm,
            "BL": 500.0 - self._calf_neutral_shift_rear_pwm,
        }
        self._calf_neutral_rad = {
            leg: calf_pwm_to_rad(pwm, leg=leg)
            for leg, pwm in self._calf_neutral_pwm.items()
        }
        rospy.loginfo(
            f"[pug_rl] Calf config: scale=({self._calf_scale_front:.2f} F, {self._calf_scale_rear:.2f} R) | "
            f"swing=({self._calf_swing_limit_front:.3f} F, {self._calf_swing_limit_rear:.3f} R) | "
            f"stance=({self._calf_stance_limit_front:.3f} F, {self._calf_stance_limit_rear:.3f} R) | "
            f"stance_pwm_margin={self._calf_stance_pwm_margin:.1f} | "
            f"duty=({self._trot_duty_factor:.2f} F, {self._rear_trot_duty_factor:.2f} R) | "
            f"swing_phase_warp={self._cpg_swing_phase_warp:.2f} | "
            f"calf_extra_lead={self._calf_extra_lead_deg:+.1f}deg | "
            f"rear_lag={self._rear_cpg_phase_lag_deg:+.1f}deg | "
            f"thigh_trim=({self._thigh_offset_trim_front:+.2f} F, {self._thigh_offset_trim_rear:+.2f} R) | "
            f"warp={self._calf_excursion_warp:.2f} ({self._calf_excursion_warp_mode}) | "
            f"neutral_pwm=(FR={self._calf_neutral_pwm['FR']:.0f}, FL={self._calf_neutral_pwm['FL']:.0f}, "
            f"BR={self._calf_neutral_pwm['BR']:.0f}, BL={self._calf_neutral_pwm['BL']:.0f})"
        )

        self._cpg_omega_scale = float(
            rospy.get_param(
                "~cpg_omega_scale", rospy.get_param("~open_loop_omega_scale", 1.0)
            )
        )
        if not 0.10 <= self._cpg_omega_scale <= 3.0:
            raise ValueError("~cpg_omega_scale must be within [0.10, 3.0]")
        self._open_loop_omega_scale = self._cpg_omega_scale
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
        )  # 40ms servo latency (legacy fallback)
        self._k_roll = float(rospy.get_param("~k_roll", K_ROLL))
        self._cpg_nom_vx = float(rospy.get_param("~cpg_nom_vx", CPG_NOM_VX))
        self._cpg_k_yaw_thigh = float(
            rospy.get_param("~cpg_k_yaw_thigh", CPG_K_YAW_THIGH)
        )
        self._cpg_k_yaw_hip = float(rospy.get_param("~cpg_k_yaw_hip", CPG_K_YAW_HIP))
        self._cpg_k_crab_hip = float(rospy.get_param("~cpg_k_crab_hip", CPG_K_CRAB_HIP))
        self._yaw_trim = float(rospy.get_param("~yaw_trim", -0.10))

        # ── Experiment Configuration (Arm & Seed) ───────────────────────────
        # Note: Interactive stdin prompts used during data/from_robot_raw trial collection
        # are commented out to allow clean, non-blocking startup and continuous locomotion.
        param_arm = rospy.get_param("~arm", "arm1")
        param_seed = rospy.get_param("~seed", 2026)
        param_trial = rospy.get_param("~trial", 1)

        self._arm_id = (
            ARM_ALIASES.get(str(param_arm).lower(), str(param_arm).lower())
            if param_arm
            else "arm1"
        )
        if self._arm_id not in ARM_DEFS:
            rospy.logwarn(
                f"[pug_rl] Unknown arm '{self._arm_id}', defaulting to 'arm1'"
            )
            self._arm_id = "arm1"
        try:
            self._seed = int(param_seed) if param_seed else 2026
        except ValueError:
            self._seed = 2026
        try:
            self._trial = int(param_trial) if param_trial else 1
        except ValueError:
            self._trial = 1

        # Run duration: -1.0 by default for continuous operation.
        # (Positive values like 20.0s were used strictly for data/from_robot_raw benchmark trials).
        self._run_duration_s = float(rospy.get_param("~run_duration_s", -1.0))

        # ── Actuator Joint State Observer (H2 Calibrated 2nd-Order vs Nominal) ──
        # Auto-select recommended observer for arm unless explicitly overridden via ROS param
        rec_obs = ARM_DEFS[self._arm_id]["default_obs"]
        if rospy.has_param("~observer_type"):
            self._observer_type = rospy.get_param("~observer_type")
        else:
            self._observer_type = rec_obs

        self._observer_wn = float(rospy.get_param("~observer_wn", 22.492))
        self._observer_zeta = float(rospy.get_param("~observer_zeta", 0.889))

        # Precompute discrete bilinear / Tustin coefficients for Model C
        _denom = (
            (4.0 / (self._dt**2))
            + (4.0 * self._observer_zeta * self._observer_wn / self._dt)
            + (self._observer_wn**2)
        )
        self._obs_b0 = (self._observer_wn**2) / _denom
        self._obs_b1 = (2.0 * self._observer_wn**2) / _denom
        self._obs_b2 = (self._observer_wn**2) / _denom
        self._obs_a1 = (-8.0 / (self._dt**2) + 2.0 * (self._observer_wn**2)) / _denom
        self._obs_a2 = (
            4.0 / (self._dt**2)
            - 4.0 * self._observer_zeta * self._observer_wn / self._dt
            + (self._observer_wn**2)
        ) / _denom

        print("-" * 74)
        print(
            f"  Selected Arm      : {self._arm_id} ({ARM_DEFS[self._arm_id]['desc']})"
        )
        print(f"  Selected Seed     : {self._seed}")
        print(f"  Trial Number      : {self._trial}")
        print(f"  Observer Mode     : {self._observer_type} (Recommended: {rec_obs})")
        print(
            f"  Fixed Run Duration: {self._run_duration_s:.1f} s ({int(self._run_duration_s * self._ctrl_hz)} steps @ {self._ctrl_hz} Hz)"
            if self._run_duration_s > 0
            else "  Locomotion Mode   : Continuous (no timeout)"
        )
        print("=" * 74 + "\n")

        rospy.loginfo(
            f"[pug_rl] Joint Observer: type={self._observer_type}, wn={self._observer_wn:.3f} rad/s, zeta={self._observer_zeta:.3f}"
        )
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
        self._obs_u_prev1 = np.zeros(12, dtype=np.float64)
        self._obs_u_prev2 = np.zeros(12, dtype=np.float64)
        self._obs_y_prev1 = np.zeros(12, dtype=np.float64)
        self._obs_y_prev2 = np.zeros(12, dtype=np.float64)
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
        # Direct-SDK attitude state (unbiased sensor-frame roll/pitch/yaw).
        self._attitude_initialized = False
        self._attitude_roll = 0.0
        self._attitude_pitch = 0.0
        self._attitude_yaw = 0.0
        self._attitude_last_monotonic = None
        self._js_recv = False
        self._imu_stamp = 0.0  # ROS time of last IMU message
        self._js_stamp = 0.0  # ROS time of last JointState message
        self._lidar_recv = False
        self._lidar_stamp = 0.0
        self._lidar_min_clr = 2.5
        self._lidar_min_front = 2.5
        self._lidar_min_left = 2.5
        self._lidar_min_right = 2.5
        self._lidar_sectors_36 = np.full(36, 2.5, dtype=np.float32)
        self._lidar_min_overall = float("inf")
        self._lidar_caution_steps = 0
        self._lidar_collision_steps = 0
        self._last_pwm_unclamped = [pwm for _, pwm in self._neutral_stand_cmd_list()]
        self._last_calf_clip_flags = {
            leg: {"lift": False, "stance": False} for leg in ("FR", "FL", "BR", "BL")
        }
        self._calf_clip_counts = {
            leg: {"lift": 0, "stance": 0} for leg in ("FR", "FL", "BR", "BL")
        }
        self._diagnostics_lock = threading.Lock()
        self._ros_callback_stats = {
            name: {
                "count": 0,
                "last_duration_ms": 0.0,
                "total_duration_ms": 0.0,
                "max_duration_ms": 0.0,
                "last_interval_ms": None,
                "last_start_monotonic": None,
            }
            for name in ("imu", "joint_states", "scan")
        }
        self._imu_poll_stats = {
            "calls": 0,
            "valid_samples": 0,
            "empty_samples": 0,
            "invalid_samples": 0,
            "errors": 0,
            "last_get_imu_ms": 0.0,
            "total_get_imu_ms": 0.0,
            "max_get_imu_ms": 0.0,
            "last_interval_ms": None,
            "last_start_monotonic": None,
        }

        # ── Startup pre-positioning phase ─────────────────────────────────────
        # Before the amplitude ramp begins, spend N steps commanding all joints
        # to zero (neutral/500 PWM). This drives calves from their stale startup
        # position to neutral so the ramp starts from a known good physical state.
        self._prepos_step = 0
        self._prepos_steps = int(rospy.get_param("~prepos_steps", 30))

        # ── Startup amplitude ramp ─────────────────────────────────────────────
        # Linearly scale CPG amplitude from 0 → 100% over the first
        # STARTUP_RAMP_STEPS control steps (~2s at the 20 Hz launch default). This prevents the
        # cold-start transient (CPG jumping into middle of oscillation) from
        # commanding a large PWM step on Step 1 and destabilizing the robot.
        self._startup_ramp_step = 0
        self._startup_ramp_steps = int(rospy.get_param("~startup_ramp_steps", 40))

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
        # Copy the ONNX policy (including its embedded observation normalizer) to the Jetson.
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

            # Contract Validation: verify model matches the 60-in / 16-out architecture
            _obs_dim = self._sess.get_inputs()[0].shape[1]
            _act_dim = self._sess.get_outputs()[0].shape[1]
            if _obs_dim != POLICY_OBS_DIM or _act_dim != POLICY_ACT_DIM:
                raise ValueError(
                    f"[pug_rl] Artifact Contract Violation! Expected ONNX policy shape "
                    f"([B, {POLICY_OBS_DIM}] -> [B, {POLICY_ACT_DIM}]), but loaded model has "
                    f"input shape {self._sess.get_inputs()[0].shape} and output shape {self._sess.get_outputs()[0].shape}. "
                    f"See docs/ARTIFACT_CONTRACT.md for contract specifications."
                )

            # Warm-up: pre-compile ONNX JIT kernels so Step 1 latency is normal
            rospy.loginfo("[pug_rl] Running ONNX warm-up pass ...")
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
        self._velocity_source = "not_initialized"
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
        self._cpg_trot_native_omega = 2.0 * math.pi / float(self._trot_period_s)
        self._cpg_trot.omega[:] = self._cpg_trot_native_omega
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

            # Broadcast hardware-polled IMU to /pug/imu/data for high-level navigator & telemetry
            # (MUST be initialized before starting the IMU poll thread)
            self._imu_pub = rospy.Publisher("/pug/imu/data", Imu, queue_size=1)
            self._attitude_yaw = 0.0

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
            self._imu_pub = None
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

        # Dynamic velocity command subscriber (for high-level navigation / teleop)
        if self.use_dynamic_cmd_vel:
            rospy.Subscriber("/cmd_vel", Twist, self._cb_cmd_vel, queue_size=1)
            rospy.loginfo(
                "[pug_rl] Subscribed to dynamic /cmd_vel (watchdog timeout: %.2fs)",
                self.cmd_vel_timeout,
            )

        # Subscribe to 2D LiDAR /scan for obstacle distance & collision telemetry logging
        rospy.Subscriber("/scan", LaserScan, self._cb_scan, queue_size=1)

        # ── Publishers (sim mode only — hardware uses board SDK directly) ─────
        if self.sim:
            self._cmd_pubs = [
                rospy.Publisher(topic, Float64, queue_size=1)
                for topic in JOINT_CMD_TOPICS
            ]

        # ── Telemetry JSON logger ─────────────────────────────────────────────
        # Asynchronous non-blocking worker thread: zero stress/delay on the 20 Hz control loop.
        import queue as _queue

        self._enable_trial_logging = bool(
            rospy.get_param("~enable_trial_logging", True)
        )
        self._log_file = None
        self._log_path = None
        self._log_queue = None
        self._log_worker_stop = None
        self._log_worker_thread = None
        self._last_cmd_list = []

        if self._enable_trial_logging:
            os.makedirs(log_dir, exist_ok=True)
            run_ts = time.strftime("%Y%m%d_%H%M%S")
            log_path = os.path.join(
                log_dir,
                f"pug_rl_{self._arm_id}_seed_{self._seed}_trial{self._trial}_{run_ts}.jsonl",
            )
            self._log_path = log_path
            self._log_file = open(log_path, "w", buffering=64 * 1024)
            self._log_queue = _queue.Queue(maxsize=3000)
            self._log_worker_stop = threading.Event()
            self._log_worker_thread = threading.Thread(
                target=self._log_worker, daemon=True, name="pug_rl_json_logger"
            )
            self._log_worker_thread.start()
            rospy.loginfo(
                f"[pug_rl] Asynchronous non-blocking JSON logger active → {self._log_path}"
            )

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
        run_start_wall = time.time()
        run_start_monotonic = time.perf_counter()
        meta = {
            "_type": "metadata",
            "schema_version": 2,
            "experiment": {
                "arm": self._arm_id,
                "arm_name": ARM_DEFS.get(self._arm_id, {}).get("name", self._arm_id),
                "arm_desc": ARM_DEFS.get(self._arm_id, {}).get("desc", ""),
                "seed": self._seed,
                "trial": self._trial,
                "target_duration_s": self._run_duration_s,
                "target_steps": int(self._run_duration_s * self._ctrl_hz),
            },
            "metadata_created_unix_s": run_start_wall,
            "metadata_created_monotonic_s": run_start_monotonic,
            "battery_voltage_mv_start": battery_mv,
            "model_path": self.model_path,
            "offsets_path": self.offsets_path,
            "artifacts": {
                "policy_model": _file_identity(self.model_path),
                "velocity_model": _file_identity(self.ve_model_path),
                "joint_offsets": _file_identity(self.offsets_path),
                "deployment_script": _file_identity(__file__),
            },
            "neutral_offsets": self._neutral_offsets.tolist(),
            "joint_names": self._joint_names,
            "ctrl_hz": ctrl_hz,
            "nominal_control_dt_s": self._dt_ctrl,
            "loop_scheduler": "rospy.Rate",
            "loop_interval_definition": "monotonic loop-start to next loop-start",
            "telemetry": {
                "format": "JSONL",
                "normal_flush_every_policy_steps": 30,
                "recovery_flush_every_record": True,
                "observation_vectors_logged": True,
            },
            "sensor_sources": {
                "imu": "ros_topic" if self.sim else "board_get_imu_background_thread",
                "joint_state": (
                    "ros_topic" if self.sim else "command_driven_actuator_estimate"
                ),
                "hardware_imu_poll_target_hz": None if self.sim else 200,
                "servo_position_readback": "startup_diagnostic_only; disabled_during_policy",
            },
            "cpg_phase_clock": "fixed_configured_dt_per_policy_step",
            "observation_dim": 60,
            "action_dim": 16,
            "observation_layout": [
                "cmd_vx_vy_yaw_3",
                "base_linear_velocity_3",
                "base_angular_velocity_3",
                "projected_gravity_3",
                "joint_position_12",
                "joint_velocity_12",
                "previous_action_16",
                "cpg_phase_sin_cos_8",
            ],
            "velocity_estimator": {
                "use_learned_ve": self.use_learned_ve,
                "model_loaded": self._ve_model is not None,
                "history_required_steps": VE_HIST_LEN,
                "smoothing_alpha": self._ve_smooth_alpha,
                "active_mode": (
                    "learned_ve" if self.use_learned_ve else "cmd_vx_proxy_aligned"
                ),
            },
            "observation_normalization": {
                "enabled": self._obs_mean is not None,
                "epsilon": self._obs_eps,
                "clip": self._obs_clip,
            },
            "runtime": {
                "platform": platform.platform(),
                "machine": platform.machine(),
                "python_version": platform.python_version(),
                "kernel": platform.release(),
                "health_at_start": _collect_runtime_health(include_power_mode=True),
            },
            "imu_acceleration_units": "m/s^2",
            "imu_gyro_units": "rad/s",
            "imu_attitude_estimator": "gyro_complementary_accel_gated",
            "actuator_tau": self._actuator_tau,
            "observer_type": self._observer_type,
            "observer_wn": self._observer_wn,
            "observer_zeta": self._observer_zeta,
            "open_loop": self.open_loop,
            "open_loop_gait": self.open_loop_gait,
            "open_loop_omega_scale": self._cpg_omega_scale,
            "cpg_omega_scale": self._cpg_omega_scale,
            "trot_period_s": 2.0 * math.pi / float(self._cpg_trot.omega[0]),
            "trot_duty_factor": self._trot_duty_factor,
            "rear_trot_duty_factor": self._rear_trot_duty_factor,
            "calf_scale_front": self._calf_scale_front,
            "calf_scale_rear": self._calf_scale_rear,
            "calf_swing_limit_front": self._calf_swing_limit_front,
            "calf_swing_limit_rear": self._calf_swing_limit_rear,
            "calf_stance_limit_front": self._calf_stance_limit_front,
            "calf_stance_limit_rear": self._calf_stance_limit_rear,
            "calf_stance_pwm_margin": self._calf_stance_pwm_margin,
            "cpg_swing_phase_warp": self._cpg_swing_phase_warp,
            "calf_extra_lead_deg": self._calf_extra_lead_deg,
            "rear_cpg_phase_lag_deg": self._rear_cpg_phase_lag_deg,
            "thigh_offset_trim_front": self._thigh_offset_trim_front,
            "thigh_offset_trim_rear": self._thigh_offset_trim_rear,
            "calf_excursion_warp": self._calf_excursion_warp,
            "calf_excursion_warp_mode": self._calf_excursion_warp_mode,
            "calf_neutral_shift_front_pwm": self._calf_neutral_shift_front_pwm,
            "calf_neutral_shift_rear_pwm": self._calf_neutral_shift_rear_pwm,
            "calf_neutral_pwm": {
                leg: int(round(pwm)) for leg, pwm in self._calf_neutral_pwm.items()
            },
            "roll_comp_gain": self._k_roll,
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
        if self._log_file:
            self._log_file.write(json.dumps(meta) + "\n")
            self._log_file.flush()
            rospy.loginfo(f"[pug_rl] Telemetry logging → {self._log_path}")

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
        self._servo_readback_monotonic = {sid: None for sid in range(1, 13)}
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
            3: int(round(self._calf_neutral_pwm["FR"])),
            6: int(round(self._calf_neutral_pwm["FL"])),
            9: int(round(self._calf_neutral_pwm["BR"])),
            12: int(round(self._calf_neutral_pwm["BL"])),  # calves
        }

        # ── PWM smoothing filter (EMA on raw PWM output) ─────────────────
        # Initialized to servo neutral positions so first command ramps in
        # from the standing pose rather than jumping from zero.
        # SDK order: [FR_calf, FL_calf, BR_calf, BL_calf, FR_thigh, FL_thigh, BR_thigh, BL_thigh, FR_hip, FL_hip, BR_hip, BL_hip]
        self._pwm_cmd_prev = np.array(
            [pwm for _, pwm in self._neutral_stand_cmd_list()],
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

            # Build cmd_list directly from configured neutral pose
            cmd_list = self._neutral_stand_cmd_list()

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
                            self._servo_readback_monotonic[sid] = time.perf_counter()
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
            self._obs_u_prev1[:] = NEUTRAL_STAND
            self._obs_u_prev2[:] = NEUTRAL_STAND
            self._obs_y_prev1[:] = NEUTRAL_STAND
            self._obs_y_prev2[:] = NEUTRAL_STAND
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

    # ── Non-blocking Telemetry Logging Worker ─────────────────────────────────

    def _enqueue_log(self, record: dict) -> None:
        """Enqueue a telemetry record for asynchronous background serialization and write.
        Takes < 5 microseconds; never blocks the 20 Hz control loop."""
        if self._log_queue is not None:
            try:
                self._log_queue.put_nowait(record)
            except Exception:
                pass  # If buffer ever fills, drop row rather than introducing control lag

    def _log_worker(self) -> None:
        """Dedicated background thread: serializes JSON and performs disk I/O outside the control loop."""
        records_since_flush = 0
        while (
            self._log_worker_stop is not None and not self._log_worker_stop.is_set()
        ) or (self._log_queue is not None and not self._log_queue.empty()):
            try:
                record = self._log_queue.get(timeout=0.1)
            except Exception:
                if (
                    records_since_flush > 0
                    and self._log_file
                    and not self._log_file.closed
                ):
                    try:
                        self._log_file.flush()
                        records_since_flush = 0
                    except Exception:
                        pass
                continue

            try:
                line = json.dumps(record)
                self._log_file.write(line + "\n")
                records_since_flush += 1
                if records_since_flush >= 20:
                    self._log_file.flush()
                    records_since_flush = 0
            except Exception as e:
                rospy.logwarn_throttle(5.0, f"[pug_rl] Log worker write error: {e}")
            finally:
                self._log_queue.task_done()

        if self._log_file and not self._log_file.closed:
            try:
                self._log_file.flush()
            except Exception:
                pass

    # ── Callbacks ─────────────────────────────────────────────────────────────

    def _record_ros_callback_timing(self, name, start_monotonic, end_monotonic):
        duration_ms = (end_monotonic - start_monotonic) * 1000.0
        with self._diagnostics_lock:
            stats = self._ros_callback_stats[name]
            previous_start = stats["last_start_monotonic"]
            stats["count"] += 1
            stats["last_duration_ms"] = duration_ms
            stats["total_duration_ms"] += duration_ms
            stats["max_duration_ms"] = max(stats["max_duration_ms"], duration_ms)
            stats["last_interval_ms"] = (
                (start_monotonic - previous_start) * 1000.0
                if previous_start is not None
                else None
            )
            stats["last_start_monotonic"] = start_monotonic

    def _diagnostics_snapshot(self):
        with self._diagnostics_lock:
            callbacks = {
                name: {
                    key: value
                    for key, value in stats.items()
                    if key != "last_start_monotonic"
                }
                for name, stats in self._ros_callback_stats.items()
            }
            imu_poll = {
                key: value
                for key, value in self._imu_poll_stats.items()
                if key != "last_start_monotonic"
            }
        return {"ros_callbacks": callbacks, "hardware_imu_poll": imu_poll}

    def _record_hardware_imu_poll(self, poll_start, call_start, call_end, result):
        duration_ms = (call_end - call_start) * 1000.0
        with self._diagnostics_lock:
            stats = self._imu_poll_stats
            previous_start = stats["last_start_monotonic"]
            stats["calls"] += 1
            stats["last_get_imu_ms"] = duration_ms
            stats["total_get_imu_ms"] += duration_ms
            stats["max_get_imu_ms"] = max(stats["max_get_imu_ms"], duration_ms)
            stats["last_interval_ms"] = (
                (poll_start - previous_start) * 1000.0
                if previous_start is not None
                else None
            )
            stats["last_start_monotonic"] = poll_start
            if result in stats:
                stats[result] += 1

    def _cb_joint_states(self, msg: JointState):
        callback_start = time.perf_counter()
        for i, name in enumerate(msg.name):
            idx = JOINT_NAME_TO_IDX.get(name)
            if idx is not None:
                self._joint_pos[idx] = msg.position[i]
                self._joint_vel[idx] = msg.velocity[i]
        # Fix 3: Ensure js_stamp is non-zero even if publisher leaves header.stamp unset
        stamp = msg.header.stamp.to_sec()
        self._js_stamp = stamp if stamp > 0.0 else rospy.Time.now().to_sec()
        self._js_recv = True
        self._record_ros_callback_timing(
            "joint_states", callback_start, time.perf_counter()
        )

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

    def _cb_cmd_vel(self, msg: Twist):
        self._last_cmd_vel_time = time.time()
        # Safety clamp to trained omnidirectional physical limits
        self.target_vx = float(np.clip(msg.linear.x, 0.0, 0.28))
        self.target_vy = float(np.clip(msg.linear.y, -0.08, 0.08))
        self.target_yaw = float(np.clip(msg.angular.z, -0.45, 0.45))

    def _cb_scan(self, msg: LaserScan):
        """Processes 2D LiDAR /scan into 36 sectors and minimum obstacle clearances for JSON telemetry."""
        callback_start = time.perf_counter()
        if msg is None or len(msg.ranges) == 0:
            return
        angles = np.arange(len(msg.ranges)) * msg.angle_increment + msg.angle_min
        ranges = np.array(msg.ranges, dtype=np.float32)
        angles = np.arctan2(np.sin(angles), np.cos(angles))

        fov_rad = math.radians(100.0)
        valid = (
            (angles >= -fov_rad)
            & (angles <= fov_rad)
            & (ranges >= 0.12)
            & np.isfinite(ranges)
            & (ranges <= msg.range_max)
        )
        active_angles = angles[valid]
        active_ranges = ranges[valid]

        sectors_36 = np.full(36, 2.5, dtype=np.float32)
        if len(active_ranges) > 0:
            min_clr = float(np.min(active_ranges))
            bin_edges = np.linspace(-fov_rad, fov_rad, 37)
            for i in range(36):
                mask = (active_angles >= bin_edges[i]) & (
                    active_angles < bin_edges[i + 1]
                )
                if np.any(mask):
                    sectors_36[i] = np.min(active_ranges[mask])
            sectors_36 = np.clip(sectors_36, 0.12, 2.5)
        else:
            min_clr = 2.5

        self._lidar_min_clr = min_clr
        self._lidar_min_right = float(np.min(sectors_36[0:14]))
        self._lidar_min_front = float(np.min(sectors_36[14:22]))
        self._lidar_min_left = float(np.min(sectors_36[22:36]))
        self._lidar_sectors_36 = sectors_36
        if min_clr < self._lidar_min_overall:
            self._lidar_min_overall = min_clr
        self._lidar_stamp = time.time()
        self._lidar_recv = True
        self._record_ros_callback_timing("scan", callback_start, time.perf_counter())

    def _cb_imu(self, msg: Imu):
        callback_start = time.perf_counter()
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
        self._record_ros_callback_timing("imu", callback_start, time.perf_counter())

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
            poll_start = time.perf_counter()
            get_imu_start = time.perf_counter()
            try:
                imu_data = self.board.get_imu()
            except Exception:
                get_imu_end = time.perf_counter()
                self._record_hardware_imu_poll(
                    poll_start, get_imu_start, get_imu_end, "errors"
                )
                raise
            get_imu_end = time.perf_counter()
            if imu_data is None:
                self._record_hardware_imu_poll(
                    poll_start, get_imu_start, get_imu_end, "empty_samples"
                )
            else:
                ax_g, ay_g, az_g, gx_dps, gy_dps, gz_dps = imu_data

                # Reject obviously corrupted UART packets before they enter
                # attitude, velocity, or policy observations.
                if (
                    not all(math.isfinite(v) for v in imu_data)
                    or max(abs(ax_g), abs(ay_g), abs(az_g)) > IMU_MAX_ACCEL_G
                    or max(abs(gx_dps), abs(gy_dps), abs(gz_dps)) > IMU_MAX_GYRO_DPS
                ):
                    self._record_hardware_imu_poll(
                        poll_start, get_imu_start, get_imu_end, "invalid_samples"
                    )
                    time.sleep(dt_imu)
                    continue
                self._record_hardware_imu_poll(
                    poll_start, get_imu_start, get_imu_end, "valid_samples"
                )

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
                    self._attitude_yaw = 0.0
                    self._attitude_initialized = True
                    attitude_dt = 0.0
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
                self._attitude_yaw += float(self._ang_vel[2]) * attitude_dt
                self._attitude_yaw = math.atan2(
                    math.sin(self._attitude_yaw), math.cos(self._attitude_yaw)
                )
                yaw = self._attitude_yaw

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

                # Publish ROS Imu topic if any subscriber is connected
                imu_pub = getattr(self, "_imu_pub", None)
                if imu_pub is not None and imu_pub.get_num_connections() > 0:
                    imu_msg = Imu()
                    imu_msg.header.stamp = rospy.Time.now()
                    imu_msg.header.frame_id = "imu_link"
                    imu_msg.orientation.w = self._quat[0]
                    imu_msg.orientation.x = self._quat[1]
                    imu_msg.orientation.y = self._quat[2]
                    imu_msg.orientation.z = self._quat[3]
                    imu_msg.angular_velocity.x = float(self._ang_vel[0])
                    imu_msg.angular_velocity.y = float(self._ang_vel[1])
                    imu_msg.angular_velocity.z = float(self._ang_vel[2])
                    imu_msg.linear_acceleration.x = float(self._accel_body[0])
                    imu_msg.linear_acceleration.y = float(self._accel_body[1])
                    imu_msg.linear_acceleration.z = float(self._accel_body[2])
                    imu_pub.publish(imu_msg)
            time.sleep(dt_imu)

    # ── CPG → hardware-semantic joint commands ───────────────────────────────

    def _shape_calf_wave(
        self,
        calf_wave: float,
        cpg_x_calf: float,
        pos_peak: float,
        stance_limit: float,
        swing_limit: float,
    ) -> float:
        """Shape calf excursion around neutral (0.0 rad) while preserving trot period.

        Maps normalized distance u = |y| / L through (exp(k*u) - 1) / (exp(k) - 1),
        which slows motion near neutral (0.0 rad) and speeds it up farther away
        without altering CPG frequency, zero-crossings, or thigh phase alignment.
        """
        clipped = float(np.clip(calf_wave, -stance_limit, swing_limit))
        k = self._calf_excursion_warp
        if k <= 1e-6:
            return clipped

        scale = (
            min(max(pos_peak, 1e-6), max(swing_limit, 1e-6))
            if clipped >= 0.0
            else max(stance_limit, 1e-6)
        )
        u = min(abs(clipped) / scale, 1.0)
        shaped = scale * (math.expm1(k * u) / math.expm1(k))
        if clipped < 0.0:
            shaped = -shaped

        if self._calf_excursion_warp_mode == "return_only" and clipped >= 0.0:
            # Keep lift-off unwarped while oscillator x > 0 (rising), blending smoothly
            # into the warped return trajectory across the swing peak (x in [-0.2, +0.2]).
            return_blend = min(max((0.2 - cpg_x_calf) / 0.4, 0.0), 1.0)
            return (1.0 - return_blend) * clipped + return_blend * shaped
        return shaped

    def _warp_leg_oscillator(
        self, theta_thigh: float, theta_calf: float, phase_shift_rad: float = 0.0
    ):
        """Compress swing phase, apply optional rear lag, and extend 4-leg stance.

        Shifts leg phase u = atan2(theta_thigh, theta_calf) by -phase_shift_rad
        (wrapped to [-pi, pi]) before applying the monotonic C-infinity warp
        u_eff = u + alpha * sin(u), then adds any extra calf phase lead beyond
        the nominal 90 deg thigh-calf offset.
        """
        alpha = getattr(self, "_cpg_swing_phase_warp", 0.0)
        lead_rad = math.radians(getattr(self, "_calf_extra_lead_deg", 0.0))
        if alpha <= 1e-6 and abs(lead_rad) <= 1e-6 and abs(phase_shift_rad) <= 1e-6:
            return theta_thigh, theta_calf
        radius = math.hypot(theta_thigh, theta_calf)
        if radius <= 1e-6:
            return theta_thigh, theta_calf
        u_raw = math.atan2(theta_thigh, theta_calf) - phase_shift_rad
        u = math.atan2(math.sin(u_raw), math.cos(u_raw))
        u_eff = u + alpha * math.sin(u) if alpha > 1e-6 else u
        return radius * math.sin(u_eff), radius * math.cos(u_eff + lead_rad)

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

        The phase/order contract mirrors training, but joint signs are expressed
        in hardware-semantic coordinates here. Isaac applies THIGH_SIGN/CALF_SIGN
        for mirrored joint-local axes; hardware sign conversion is handled by
        _action_to_pwm (thigh PWM polarity) and the per-leg calf LUTs.

        BUG HISTORY (v1-v8): ctrl was written AND read with IDX (leg-ordered) but
        _action_to_pwm expected type-ordered input. This caused garbled cross-leg
        joint assignments (e.g. lf_calf value being sent to FR_hip servo).
        """
        roll, pitch = self._rpy[0], self._rpy[1]
        ctrl = np.zeros(12)
        for i, leg in enumerate(LEG_ORDER):
            # READ: CPG phase indices (IDX, leg-ordered, matches MuJoCo/CPG internal state)
            cpg_hip, cpg_thigh, cpg_calf = IDX[leg]
            # WRITE: joint target indices (JOINT_IDX, type-ordered, consumed by _action_to_pwm)
            j_hip, j_thigh, j_calf = JOINT_IDX[leg]

            hs = HIP_SIGN[leg]
            cs = CALF_SIGN[leg]

            # PMTG: policy directly outputs absolute amplitudes (no residual delta)
            curr_hip_amp = float(
                hip_signed[i]
            )  # already in [-HIP_AMP_MAX, +HIP_AMP_MAX]
            curr_thigh_amp = float(thigh_amp[i])  # in [THIGH_AMP_MIN, THIGH_AMP_MAX]

            # Base offsets computed dynamically from omnidirectional velocity (matches rospug_env.py)
            v = abs(self.cmd_vx) + abs(self.cmd_vy) + 0.15 * abs(self.cmd_yaw)
            vx_scale = float(
                np.clip(self.cmd_vx / max(self._cpg_nom_vx, 1e-4), 0.0, 1.4)
            )
            is_front = leg in ("lf", "rf")
            base_df = (
                self._trot_duty_factor if is_front else self._rear_trot_duty_factor
            )
            if gait_id == 1:
                # Trot duty factor: front 0.60 yields 50ms 4-leg support overlap; rear can
                # use a smaller offset factor so calves clear 500 PWM throughout swing.
                dynamic_duty_factor = float(
                    np.clip(base_df - 0.10 * (v - 0.20), 0.50, 0.75)
                )
            else:
                dynamic_duty_factor = max(0.75, min(0.80, 0.80 - 0.10 * v))

            # PMTG: apply smooth per-pair calf amplitude scaling to the policy output
            # so front lift stays lower than rear without flat-top swing clipping.
            # calf_amp order: [lf=0, lb=1, rf=2, rb=3] — matches LEG_ORDER
            c_amp_scale = self._calf_scale_front if is_front else self._calf_scale_rear
            c_amp = float(calf_amp[i]) * c_amp_scale

            calf_offset = c_amp * math.sin(math.pi * (dynamic_duty_factor - 0.5))
            hip_base = 0.0

            # Note: Hardcoded pitch correction removed to match Isaac Lab CPG.
            # The RL policy handles pitch natively via delta_thigh.

            # Roll compensation (matches visualize_gaits.py & rospug_env.py)
            if leg in ["lf", "lb"]:
                hip_base += self._k_roll * roll
            else:
                hip_base -= self._k_roll * roll

            # Kinematic CPG Hip Prior (Oncilla AA turning + lateral crabbing, in phase with theta[cpg_thigh]):
            # Forward motion feedforward yaw trim: cancels chassis natural leftward drift during walking.
            # Scaled by forward speed (vx_scale) so in-place pivot turns and neutral stand remain unaffected.
            trim_scale = float(
                np.clip(self.cmd_vx / max(self._cpg_nom_vx, 1e-4), 0.0, 1.4)
            )
            effective_yaw = self.cmd_yaw + self._yaw_trim * trim_scale

            aa_sign = 1.0 if leg in ("lf", "rb") else -1.0
            crab_sign = 1.0 if leg in ("lf", "lb") else -1.0
            kin_hip_amp = (
                aa_sign * self._cpg_k_yaw_hip * effective_yaw
                + crab_sign * self._cpg_k_crab_hip * self.cmd_vy
            )

            phase_lag_deg = (
                0.0 if is_front else getattr(self, "_rear_cpg_phase_lag_deg", 0.0)
            )
            theta_thigh, theta_calf = self._warp_leg_oscillator(
                float(theta[cpg_thigh]),
                float(theta[cpg_calf]),
                phase_shift_rad=math.radians(phase_lag_deg),
            )

            ctrl[j_hip] = float(
                np.clip(
                    (hs * curr_hip_amp + kin_hip_amp) * theta_thigh + hip_base,
                    -0.15,
                    0.15,  # hard limit: ±36 PWM, within physical ±37 PWM range
                )
            )  # hip_signed + kinematic turning/crabbing drive lateral swing

            # Thigh command uses one shared hardware-semantic sign: positive is
            # forward for both sides. _action_to_pwm maps this to PWM >300 on the
            # right and PWM <700 on the left. Isaac instead multiplies by
            # THIGH_SIGN because its mirrored joints use opposite local axes.
            # Kinematic CPG Differential Steering Prior (ASL + Tank pivot):
            side_sign = -1.0 if leg in ("lf", "lb") else 1.0
            eff_thigh_amp = float(
                np.clip(
                    curr_thigh_amp * vx_scale
                    + side_sign * self._cpg_k_yaw_thigh * effective_yaw,
                    -0.45,
                    0.45,
                )
            )
            thigh_trim = (
                getattr(self, "_thigh_offset_trim_front", 0.0)
                if is_front
                else getattr(self, "_thigh_offset_trim_rear", 0.0)
            )
            ctrl[j_thigh] = eff_thigh_amp * theta_thigh + thigh_offset[i] + thigh_trim

            # Same calf trajectory expression as Isaac; the sign convention differs
            # intentionally because hardware polarity/nonlinearity is handled by LUTs.
            # Positive phase is the swing/lift half-cycle; cap stance and swing separately.
            stance_amp = min(c_amp, PMTG_CALF_STANCE_AMP_MAX)
            stance_cap = (
                self._calf_stance_limit_front if is_front else self._calf_stance_limit_rear
            )
            # Cap stance flexion per pair so shifted rear neutrals hold knee height without
            # over-extending down into roll/pitch collapse.
            stance_limit = min(
                stance_amp * math.sin(math.pi * (dynamic_duty_factor - 0.5)),
                stance_cap,
            )
            calf_wave = c_amp * theta_calf - calf_offset
            swing_limit = (
                self._calf_swing_limit_front if is_front else self._calf_swing_limit_rear
            )
            cpg_x_calf = (
                -theta_thigh
                if (
                    getattr(self, "_cpg_swing_phase_warp", 0.0) > 1e-6
                    or abs(phase_lag_deg) > 1e-6
                )
                else (
                    float(self._cpg_trot.x[cpg_calf])
                    if hasattr(self, "_cpg_trot")
                    else 0.0
                )
            )
            shaped_calf = self._shape_calf_wave(
                calf_wave=calf_wave,
                cpg_x_calf=cpg_x_calf,
                pos_peak=c_amp - calf_offset,
                stance_limit=stance_limit,
                swing_limit=swing_limit,
            )
            ctrl[j_calf] = cs * shaped_calf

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
        Update the trunk velocity estimate.

        Modes:
          1. use_learned_ve=True: Evaluates the trained ONNX/TorchScript Velocity Estimator
             over the 50-step (2.5s) sliding proprioceptive history buffer (obs[6:60]).
             Applies exponential moving average (EMA) smoothing with alpha=self._ve_smooth_alpha.
             Falls back to commanded velocity proxy if VE model is unavailable or history is priming.
          2. use_learned_ve=False (Default): Uses commanded forward velocity proxy:
             lin_vel[0] = cmd_vx, lin_vel[1:3] = 0.0.
             This maintains exact observation distribution parity with Isaac Lab training
             (rospug_env.py lines 483-489) and avoids unmodeled lateral/vertical velocity drift.
        """
        if (
            self.use_learned_ve
            and self._ve_model is not None
            and len(self._ve_hist) == VE_HIST_LEN
        ):
            try:
                # Shape: [1, VE_INPUT_DIM] = [1, 2700]
                ve_in = np.asarray(self._ve_hist, dtype=np.float32).reshape(
                    1, VE_INPUT_DIM
                )
                ve_raw = self._ve_model.run(
                    [self._ve_out_name], {self._ve_in_name: ve_in}
                )[0][0]

                # Apply EMA smoothing to suppress step-to-step neural estimation noise
                alpha = self._ve_smooth_alpha
                self._vel_est_smooth = (
                    alpha * ve_raw + (1.0 - alpha) * self._vel_est_smooth
                )

                # Clip to physical limits
                np.clip(
                    self._vel_est_smooth,
                    -VEL_EST_CLIP,
                    VEL_EST_CLIP,
                    out=self._vel_est_smooth,
                )
                self._lin_vel[:] = self._vel_est_smooth
                self._velocity_source = "learned_ve"
                return
            except Exception as e:
                rospy.logwarn_throttle(
                    2.0,
                    f"[pug_rl] Learned VE inference failed ({e}), falling back to cmd_vx proxy",
                )

        # Commanded velocity proxy (default active deployment)
        self._lin_vel[0] = float(self.cmd_vx)
        self._lin_vel[1] = 0.0
        self._lin_vel[2] = 0.0
        self._velocity_source = "cmd_vx_proxy_aligned"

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
          [0:3]   angular velocity (raw gyro xyz; no training-side clipping)
          [3:6]   projected gravity in body frame (from quaternion)
          [6:18]  joint positions (relative to default_joint_pos, Isaac Lab order)
          [18:30] joint velocities (Isaac Lab order)
          [30:46] previous action (16-dim)
          [46:54] CPG phase sin/cos × 4 thighs
        """
        prop = np.zeros(VE_OBS_DIM, dtype=np.float32)

        # [0:3] angular velocity — training adds small noise but does not clip.
        # Keep the raw hardware gyro reading; hardware sensor noise is naturally present.
        prop[0:3] = self._ang_vel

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
        # The baseline mode uses the commanded forward speed proxy, matching
        # Isaac Lab's training observation. In the opt-in learned-VE mode, pass
        # the estimate produced by _update_velocity() to the policy instead.
        # During prepositioning, _lin_vel is explicitly held at zero.
        if self.use_learned_ve and self._ve_model is not None:
            obs[3:6] = self._lin_vel
        else:
            obs[3] = self.cmd_vx
            obs[4] = self.cmd_vy
            obs[5] = 0.0
        obs[6:60] = prop_frame
        return obs

    # ── Joint publisher ───────────────────────────────────────────────────────

    def _neutral_stand_cmd_list(self):
        """Return the 12-servo neutral stand [id, pwm] list in SDK SERVO_ID_ORDER."""
        return [
            [3, int(round(self._calf_neutral_pwm["FR"]))],
            [6, int(round(self._calf_neutral_pwm["FL"]))],
            [9, int(round(self._calf_neutral_pwm["BR"]))],
            [12, int(round(self._calf_neutral_pwm["BL"]))],
            [2, 300],
            [5, 700],
            [8, 300],
            [11, 700],
            [1, 500],
            [4, 500],
            [7, 500],
            [10, 500],
        ]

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

        # Standing-neutral angle per leg evaluated at configured calf neutral PWMs
        CN = self._calf_neutral_rad

        # FR=rf: hip=ctrl[2], thigh=ctrl[6], calf=ctrl[10]
        # Calf: convert the hardware-semantic command through the FR cubic
        # calibration. Do not apply Isaac's CALF_SIGN here; each calibrated LUT
        # carries the physical servo/linkage direction and nonlinear response.
        pwm[0] = rad_to_calf_pwm(CN["FR"] - ctrl[10], leg="FR")
        # Thigh (ID2, center=300): +(ctrl) maps sim-forward to HW-forward (>300)
        pwm[4] = +(ctrl[6]) * RAD_TO_PWM + 300
        # Hip (ID1, <500=Out): -(ctrl) moves hip outward (PWM↓)
        pwm[8] = -(ctrl[2]) * RAD_TO_PWM + 500

        # FL=lf: hip=ctrl[0], thigh=ctrl[4], calf=ctrl[8]
        # FL cubic calibration converts command angle to its measured
        # direction/nonlinear PWM response; this may differ from the right-side LUT.
        pwm[1] = rad_to_calf_pwm(CN["FL"] - ctrl[8], leg="FL")
        # Left thigh: positive hardware-semantic ctrl maps to PWM <700 (forward);
        # the polarity conversion is performed here, not in the hardware CPG mapping.
        pwm[5] = -(ctrl[4]) * RAD_TO_PWM + 700
        # Hip (ID4, >500=Out): +(ctrl) moves hip outward (PWM↑)
        pwm[9] = +(ctrl[0]) * RAD_TO_PWM + 500

        # BR=rb: hip=ctrl[3], thigh=ctrl[7], calf=ctrl[11]
        # BR calf: use its own measured cubic mapping, including physical polarity.
        pwm[2] = rad_to_calf_pwm(CN["BR"] - ctrl[11], leg="BR")
        # Thigh (ID8, center=300): +(ctrl) maps sim-forward to HW-forward (>300)
        pwm[6] = +(ctrl[7]) * RAD_TO_PWM + 300
        # Hip (ID7, >500=Out): +(ctrl) moves hip outward (PWM↑)
        pwm[10] = +(ctrl[3]) * RAD_TO_PWM + 500

        # BL=lb: hip=ctrl[1], thigh=ctrl[5], calf=ctrl[9]
        # BL calf: use its own measured cubic mapping, including physical polarity.
        pwm[3] = rad_to_calf_pwm(CN["BL"] - ctrl[9], leg="BL")
        # Left thigh: same hardware-semantic polarity conversion as FL.
        pwm[7] = -(ctrl[5]) * RAD_TO_PWM + 700
        # Hip (ID10, <500=Out): -(ctrl) moves hip outward (PWM↓)
        pwm[11] = -(ctrl[1]) * RAD_TO_PWM + 500

        # ── Per-servo hard limits from physical calibration (ROSPug 12-Servo Calibrator) ──
        # Source: physical end-stop sweep on real hardware, 2023-03-02.
        # Layout: [FR_calf, FL_calf, BR_calf, BL_calf, FR_thigh, FL_thigh, BR_thigh, BL_thigh, FR_hip, FL_hip, BR_hip, BL_hip]
        # A 30 PWM safety buffer (~7°) is subtracted from each physical end-stop to
        # prevent jamming the servo gears against the mechanical hard stop.
        _BUF = 30  # PWM safety buffer
        stance_lo = int(round(500.0 - self._calf_stance_pwm_margin))
        stance_hi = int(round(500.0 + self._calf_stance_pwm_margin))
        PWM_LO = [
            310 + _BUF,  # FR_calf  (ID3):  physical lo=310 (swing/lift side)
            max(340 + _BUF, stance_lo),  # FL_calf  (ID6):  stance clamp (default 495)
            315 + _BUF,  # BR_calf  (ID9):  physical lo=315 (swing/lift side)
            max(325 + _BUF, stance_lo),  # BL_calf  (ID12): stance clamp (default 495)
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
            min(720 - _BUF, stance_hi),  # FR_calf  (ID3):  stance clamp (default 505)
            690 - _BUF,  # FL_calf  (ID6):  physical hi=690 (swing/lift side)
            min(680 - _BUF, stance_hi),  # BR_calf  (ID9):  stance clamp (default 505)
            650 - _BUF,  # BL_calf  (ID12): physical hi=650 (swing/lift side)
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
        self._last_pwm_unclamped = [int(round(p)) for p in pwm]
        self._last_calf_clip_flags = {
            "FR": {
                "lift": bool(pwm[0] < PWM_LO[0] - 0.5),
                "stance": bool(pwm[0] > PWM_HI[0] + 0.5),
            },
            "FL": {
                "lift": bool(pwm[1] > PWM_HI[1] + 0.5),
                "stance": bool(pwm[1] < PWM_LO[1] - 0.5),
            },
            "BR": {
                "lift": bool(pwm[2] < PWM_LO[2] - 0.5),
                "stance": bool(pwm[2] > PWM_HI[2] + 0.5),
            },
            "BL": {
                "lift": bool(pwm[3] > PWM_HI[3] + 0.5),
                "stance": bool(pwm[3] < PWM_LO[3] - 0.5),
            },
        }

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
            for _leg, _flags in self._last_calf_clip_flags.items():
                if _flags["lift"]:
                    self._calf_clip_counts[_leg]["lift"] += 1
                if _flags["stance"]:
                    self._calf_clip_counts[_leg]["stance"] += 1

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
            self._last_cmd_list = cmd_list

            try:
                # 1.1x trajectory: only 3ms extra over loop period — EMA already provides
                # the smoothness, so we don't need a large trajectory margin here.
                self.board.bus_servo_set_position(self._dt * 1.1, cmd_list)
            except Exception as e:
                rospy.logerr(f"[pug_rl] Hardware write failed during step: {e}")

            # Software actuator model (no encoders on PWM servos)
            # Convert hardware-semantic ctrl to Isaac Lab URDF joint sign convention
            # for software observer feedback (obs[12:36]): LF/LB thighs (4,5) and calves (8,9)
            # are negated in rospug_env.py via THIGH_SIGN=-1 and CALF_SIGN=-1.
            isaac_obs_sign = np.array(
                [1.0, 1.0, 1.0, 1.0, -1.0, -1.0, 1.0, 1.0, -1.0, -1.0, 1.0, 1.0],
                dtype=ctrl.dtype,
            )
            obs_ctrl = ctrl * isaac_obs_sign
            if self._observer_type == "calibrated_2nd_order":
                new_pos = (
                    self._obs_b0 * obs_ctrl
                    + self._obs_b1 * self._obs_u_prev1
                    + self._obs_b2 * self._obs_u_prev2
                    - self._obs_a1 * self._obs_y_prev1
                    - self._obs_a2 * self._obs_y_prev2
                )
                self._obs_u_prev2[:] = self._obs_u_prev1
                self._obs_u_prev1[:] = obs_ctrl
                self._obs_y_prev2[:] = self._obs_y_prev1
                self._obs_y_prev1[:] = new_pos
            else:
                # First-order LPF simulates 40ms servo lag for obs feedback
                alpha = self._dt / (self._actuator_tau + self._dt)
                new_pos = (1.0 - alpha) * self._joint_pos + alpha * obs_ctrl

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

                # Command configured hardware neutral stand directly
                cmd_list = self._neutral_stand_cmd_list()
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
                    self._obs_u_prev1[:] = self._joint_pos
                    self._obs_u_prev2[:] = self._joint_pos
                    self._obs_y_prev1[:] = self._joint_pos
                    self._obs_y_prev2[:] = self._joint_pos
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
        loop_index = 0
        recovery_loop_count = 0
        t_run_wall = time.time()
        t_run_monotonic = time.perf_counter()
        t_last_step_monotonic = None
        last_phase_update_monotonic = None
        previous_verbose_log_ms = 0.0
        previous_json_encode_ms = 0.0
        previous_json_write_flush_ms = 0.0
        previous_rate_sleep_ms = 0.0

        if self._enable_trial_logging:
            run_start_record = {
                "_type": "run_start",
                "wall_unix_s": t_run_wall,
                "monotonic_s": t_run_monotonic,
                "ros_time_s": rospy.Time.now().to_sec(),
            }
            self._enqueue_log(run_start_record)

        lstm_states = None
        episode_start = np.array([True])

        # Velocity ramp-up limit (~2 seconds to reach 0.3 m/s)
        accel_limit = 0.15
        max_delta = accel_limit * self._dt

        # Joint staleness tracking (Finding 1)
        _js_stale_warn_step = 0  # last step we emitted a stale-JS warning

        max_policy_steps = (
            int(self._run_duration_s * self._ctrl_hz) if self._run_duration_s > 0 else 0
        )

        while not rospy.is_shutdown():
            # ── Fixed Duration Check (used during data/from_robot_raw protocol) ─
            # Only active if run_duration_s > 0. For continuous operation, this is bypassed.
            if self._run_duration_s > 0:
                elapsed_run_s = time.perf_counter() - t_run_monotonic
                if elapsed_run_s >= self._run_duration_s or step >= max_policy_steps:
                    rospy.loginfo(
                        f"\n[pug_rl] ⏱️ {self._run_duration_s:.1f}s trial duration reached ({elapsed_run_s:.2f}s, {step} policy steps). "
                        f"Stopping locomotion safely..."
                    )
                    break

            loop_index += 1
            t0_wall = time.time()
            t0_monotonic = time.perf_counter()
            # Monotonic start-to-start timing is immune to wall-clock adjustments.
            step_gap_ms = (
                (t0_monotonic - t_last_step_monotonic) * 1000.0
                if t_last_step_monotonic is not None
                else None
            )
            t_last_step_monotonic = t0_monotonic
            if step_gap_ms is not None and step_gap_ms > 2.0 * self._dt_ctrl * 1000.0:
                rospy.logwarn_throttle(
                    1.0,
                    f"[pug_rl] ⚠ LOOP STALL {step_gap_ms:.0f}ms at step {step}  "
                    f"roll={math.degrees(self._rpy[0]):+.1f}°  "
                    f"pitch={math.degrees(self._rpy[1]):+.1f}°  "
                    f"gyro_mag={math.sqrt(sum(v**2 for v in self._ang_vel)):.2f} rad/s",
                )

            # ── Recovery Gate — check BEFORE policy inference ──────────────────────
            # Enabled only on hardware (sim has no real falling risk) and when configured
            recovery_gate_ms = 0.0
            if not self.sim and self._enable_recovery_gate:
                t_recovery_check = time.perf_counter()
                in_recovery, lstm_states = self._recovery_gate(lstm_states)
                recovery_gate_ms = (time.perf_counter() - t_recovery_check) * 1000.0
                if in_recovery:
                    recovery_loop_count += 1
                    # Reset command velocity to 0 to prevent lunging upon resume
                    self.cmd_vx = 0.0
                    self.cmd_vy = 0.0
                    self.cmd_yaw = 0.0
                    recovery_health = None
                    recovery_health_ms = 0.0
                    if loop_index % max(1, 2 * self._ctrl_hz) == 0:
                        t_recovery_health = time.perf_counter()
                        recovery_health = _collect_runtime_health()
                        recovery_health_ms = (
                            time.perf_counter() - t_recovery_health
                        ) * 1000.0
                    recovery_sleep_start_mono = time.perf_counter()
                    rate.sleep()
                    recovery_sleep_ms = (
                        time.perf_counter() - recovery_sleep_start_mono
                    ) * 1000.0
                    previous_rate_sleep_ms = recovery_sleep_ms
                    previous_verbose_log_ms = 0.0
                    if self._enable_trial_logging:
                        rec_log = {
                            "_type": "recovery_step",
                            "loop_index": loop_index,
                            "step": step,
                            "ros_time": round(rospy.Time.now().to_sec(), 6),
                            "wall_time": round(
                                time.perf_counter() - t_run_monotonic, 6
                            ),
                            "timestamps_s": {
                                "loop_start_unix": t0_wall,
                                "loop_start_monotonic": t0_monotonic,
                                "record_monotonic": time.perf_counter(),
                            },
                            "timing_ms": {
                                "loop_start_to_start": (
                                    round(step_gap_ms, 3)
                                    if step_gap_ms is not None
                                    else None
                                ),
                                "recovery_gate": round(recovery_gate_ms, 3),
                                "runtime_health_sample": round(recovery_health_ms, 3),
                                "rate_sleep": round(recovery_sleep_ms, 3),
                            },
                            "system_health": recovery_health,
                            "execution_diagnostics": self._diagnostics_snapshot(),
                            "velocity_source": self._velocity_source,
                            "cmd": {"vx": 0.0, "vy": 0.0, "yaw": 0.0},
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
                            "stamps": {
                                "imu": round(self._imu_stamp, 6),
                                "js": round(self._js_stamp, 6),
                                "imu_age_s": (
                                    round(
                                        rospy.Time.now().to_sec() - self._imu_stamp,
                                        6,
                                    )
                                    if self._imu_stamp > 0.0
                                    else None
                                ),
                            },
                        }
                        self._enqueue_log(rec_log)
                    continue  # skip RL inference entirely while recovering

            # ── Command Watchdog ──────────────────────────────────────────────────
            if self.use_dynamic_cmd_vel and (
                time.time() - self._last_cmd_vel_time > self.cmd_vel_timeout
            ):
                self.target_vx = 0.0
                self.target_vy = 0.0
                self.target_yaw = 0.0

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
            _cmd_speed = abs(self.cmd_vx) + abs(self.cmd_vy) + 0.15 * abs(self.cmd_yaw)
            _is_stationary = _cmd_speed < 1e-3
            omega_blend = self._cpg_trot_native_omega * self._cpg_omega_scale
            self._cpg_trot.omega[:] = omega_blend
            phase_step_ms = 0.0
            phase_update_start_monotonic = None
            phase_update_wall_dt_s = None

            if not _in_prepos and not _is_stationary:
                # Matches rospug_env.py CPG integration (one large step rather than micro-steps)
                t_phase_step = time.perf_counter()
                phase_update_start_monotonic = t_phase_step
                if last_phase_update_monotonic is not None:
                    phase_update_wall_dt_s = (
                        phase_update_start_monotonic - last_phase_update_monotonic
                    )
                theta_trot = self._cpg_trot.step(self._dt_ctrl)
                phase_step_ms = (time.perf_counter() - t_phase_step) * 1000.0
                last_phase_update_monotonic = phase_update_start_monotonic
            else:
                # Frozen during prepos or stationary zero-command: read current y without advancing.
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
            cpg_phase_angles = {}
            for k, ti in enumerate(thigh_indices):
                phase_y = theta_trot[ti]
                phase_x = self._cpg_trot.x[ti]
                angle = math.atan2(phase_y, phase_x)
                cpg_phase_angles[LEG_ORDER[k]] = angle
                cpg_phases[k] = math.sin(angle)  # sin block: obs[52:56]
                cpg_phases[k + 4] = math.cos(angle)  # cos block: obs[56:60]

            # Build current step proprioceptive frame (54-dim, obs[6:60])
            t_prop_frame = time.perf_counter()
            prop_frame = self._build_prop_frame(cpg_phases)

            # Append current step's proprioception to VE history buffer BEFORE estimation
            # so the history window spans [t-49, ..., t], precisely matching training
            self._ve_hist.append(prop_frame)
            prop_frame_ms = (time.perf_counter() - t_prop_frame) * 1000.0

            # Update velocity estimate: during prepos / standing neutral, mask velocity to 0
            velocity_update_ms = 0.0
            if self._prepos_step < self._prepos_steps:
                self._lin_vel[:] = 0.0
                self._velocity_source = "prepositioning_zero"
            else:
                t_velocity = time.perf_counter()
                self._update_velocity()
                velocity_update_ms = (time.perf_counter() - t_velocity) * 1000.0

            # Assemble full 60-dim policy observation vector
            t_observation = time.perf_counter()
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
            observation_build_ms = (time.perf_counter() - t_observation) * 1000.0

            if self.open_loop:
                inference_ms = 0.0
                action = np.zeros(16, dtype=np.float32)
                raw_action = action
            else:
                # Policy inference — ONNX (Isaac Lab rsl_rl export)
                t_inf_start = time.perf_counter()
                action = self._sess.run(
                    [self._output_name],
                    {self._input_name: obs_norm[None].astype(np.float32)},
                )[0][0]
                inference_ms = (time.perf_counter() - t_inf_start) * 1000.0
                # GPO transform: training applies beta_t * tanh(a / beta_t) in
                # _pre_physics_step. At deploy time beta_t=1.0 (play mode), so this
                # reduces to tanh(a). Hard clipping [-1,1] diverges from this at
                # saturation — v111 shows 50% of steps saturated, making this material.
                raw_action = np.tanh(action)

            # Save raw logit NOW before it is overwritten by the EMA blend below.
            # Training stores self.actions (raw logit) as previous_actions in obs[44:60].
            action_logit = action.copy()
            t_action_prepare = time.perf_counter()

            # Removed Action EMA smoothing to match training environment exactly.
            action = raw_action

            # PMTG decode: policy outputs 16 parameters (absolute amplitudes/offsets)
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

            # Smooth stationary stance gate: when commanded velocity (vx, vy, yaw) is zero,
            # scale all joint amplitudes (including calves and thigh offsets) smoothly to 0
            # so the robot stands still in neutral pose instead of pumping calves in place.
            motion_scale = float(np.clip(_cmd_speed / 0.04, 0.0, 1.0))
            ctrl_policy = ctrl_policy * motion_scale
            # Save the target joint positions WITHOUT default_joint_pos applied.
            # This is critical because `self._last_cmd_ctrl` is fed back into the `obs` vector,
            # and Isaac Lab's observation standardizer expects these to be zero-mean residuals.
            self._last_cmd_ctrl = ctrl_policy.copy()

            # Note: In the 16-dim architecture, default_joint_pos is np.zeros(12).
            # The policy outputs dynamic thigh offsets natively, removing the need for URDF leans.
            ctrl_policy = ctrl_policy + self._default_joint_pos

            action_prepare_ms = (time.perf_counter() - t_action_prepare) * 1000.0
            t_publish = time.perf_counter()
            self._publish_joints(ctrl_policy)
            command_publish_ms = (time.perf_counter() - t_publish) * 1000.0
            # Two separate prev-action states:
            #   _prev_action         = raw ONNX logit    → obs[44:60], matches training self.actions
            #   _prev_action_bounded = EMA output (bounded) → proper recursive IIR next cycle
            # The IIR recurrence is: y[t] = tau*y[t-1] + (1-tau)*x[t]
            # where x[t]=raw_action (bounded tanh input) and y[t]=action (EMA output).
            # Storing the EMA OUTPUT (not the input) makes the filter properly recursive.
            self._prev_action = action_logit.copy()  # raw logit (obs feedback)
            self._prev_action_bounded = action.copy()  # EMA output (IIR state)

            step += 1
            step_ms = (time.perf_counter() - t0_monotonic) * 1000.0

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
            readback_ms = 0.0
            readback_start_mono = None
            readback_end_mono = None
            # Per-step servo polling is intentionally disabled: the SDK read is
            # blocking and must not add serial-bus or loop-timing load during RL.
            poll_sid = None
            pwm_prepare_start = time.perf_counter()
            if not self.sim:
                if self._last_cmd_list:
                    pwm_log = {str(sid): pwm for sid, pwm in self._last_cmd_list}
                else:
                    hw_ctrl_log = ctrl_policy + self._neutral_offsets
                    pwm_vals_log = self._action_to_pwm(hw_ctrl_log)
                    pwm_log = {
                        str(sid): int(pwm)
                        for sid, pwm in zip(SERVO_ID_LOG, pwm_vals_log)
                    }
                for sid_str, pwm in pwm_log.items():
                    sid = int(sid_str)
                    self._pwm_min[sid] = min(self._pwm_min[sid], pwm)
                    self._pwm_max[sid] = max(self._pwm_max[sid], pwm)
                pwm_prepare_ms = (time.perf_counter() - pwm_prepare_start) * 1000.0
            else:
                pwm_log = {}
                pwm_prepare_ms = (time.perf_counter() - pwm_prepare_start) * 1000.0

            runtime_health = None
            runtime_health_ms = 0.0
            if loop_index % max(1, 2 * self._ctrl_hz) == 0:
                t_health = time.perf_counter()
                runtime_health = _collect_runtime_health()
                runtime_health_ms = (time.perf_counter() - t_health) * 1000.0
            record_monotonic = time.perf_counter()
            record_ros_time = rospy.Time.now().to_sec()

            # ── Non-blocking asynchronous telemetry logging ───────────────────────
            if self._enable_trial_logging:
                log_data = {
                    "_type": "policy_step",
                    "loop_index": loop_index,
                    "step": step,
                    "ros_time": round(record_ros_time, 6),
                    "wall_time": round(time.perf_counter() - t_run_monotonic, 6),
                    "timestamps_s": {
                        "loop_start_unix": t0_wall,
                        "loop_start_monotonic": t0_monotonic,
                        "command_publish_start_monotonic": t_publish,
                        "command_publish_end_monotonic": t_publish
                        + command_publish_ms / 1000.0,
                        "cpg_phase_update_start_monotonic": phase_update_start_monotonic,
                        "servo_readback_start_monotonic": readback_start_mono,
                        "servo_readback_end_monotonic": readback_end_mono,
                        "record_monotonic": record_monotonic,
                    },
                    "loop_interval_valid": step_gap_ms is not None,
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
                    "velocity_source": self._velocity_source,
                    "cmd": {
                        "vx": round(self.cmd_vx, 4),
                        "vy": round(self.cmd_vy, 4),
                        "yaw": round(self.cmd_yaw, 4),
                        "yaw_trim": round(self._yaw_trim, 4),
                        "target_vx": round(self.target_vx, 4),
                        "target_vy": round(self.target_vy, 4),
                        "target_yaw": round(self.target_yaw, 4),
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
                    "pwm_unclamped": (
                        {
                            str(sid): int(p)
                            for sid, p in zip(SERVO_ID_LOG, self._last_pwm_unclamped)
                        }
                        if not self.sim
                        else {}
                    ),
                    "calf_clipped": (
                        dict(self._last_calf_clip_flags) if not self.sim else {}
                    ),
                    "servo_readback_poll": {
                        "enabled": False,
                        "attempted": False,
                        "servo_id": poll_sid,
                        "success": None,
                        "error": None,
                    },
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
                                "target_pwm_at_readback": self._servo_cmd_at_readback[
                                    sid
                                ],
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
                                "age_s": (
                                    round(
                                        record_monotonic
                                        - self._servo_readback_monotonic[sid],
                                        4,
                                    )
                                    if self._servo_readback_monotonic[sid] is not None
                                    else None
                                ),
                                "sequence": self._servo_readback_seq[sid],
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
                        "bounded": [round(float(v), 4) for v in action],
                        "policy_logits": [round(float(v), 4) for v in action_logit],
                        "thigh_amp": [round(float(v), 4) for v in thigh_amp_new],
                        "hip_signed": [round(float(v), 4) for v in hip_signed_new],
                        "calf_amp": [round(float(v), 4) for v in calf_amp_new],
                        "thigh_offset": [round(float(v), 4) for v in thigh_offset_new],
                        "ctrl": [round(float(v), 4) for v in ctrl],
                        "saturation_frac": round(action_sat_frac, 3),
                    },
                    "cpg": {
                        "gait": "TROT",
                        "phase_clock": "fixed_configured_dt_per_policy_step",
                        "phase_advanced": not _in_prepos,
                        "phase_dt_configured_s": (
                            self._dt_ctrl if not _in_prepos else 0.0
                        ),
                        "phase_update_wall_interval_s": phase_update_wall_dt_s,
                        "phase_angle_rad_per_leg": {
                            leg: round(float(angle), 6)
                            for leg, angle in cpg_phase_angles.items()
                        },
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
                        "loop_start_to_start": (
                            round(step_gap_ms, 3) if step_gap_ms is not None else None
                        ),
                        "cpg_phase_step": round(phase_step_ms, 3),
                        "prop_frame_and_ve_history": round(prop_frame_ms, 3),
                        "inference": round(inference_ms, 3),
                        "velocity_update": round(velocity_update_ms, 3),
                        "observation_build_and_normalize": round(
                            observation_build_ms, 3
                        ),
                        "action_prepare": round(action_prepare_ms, 3),
                        "command_publish": round(command_publish_ms, 3),
                        "servo_readback": round(readback_ms, 3),
                        "loop_start_to_command_publish_end": round(step_ms, 3),
                        "runtime_health_sample": round(runtime_health_ms, 3),
                        "pwm_prepare": round(pwm_prepare_ms, 3),
                        "recovery_gate": round(recovery_gate_ms, 3),
                        "previous_verbose_log": round(previous_verbose_log_ms, 3),
                        "previous_json_encode": round(previous_json_encode_ms, 3),
                        "previous_json_write_flush": round(
                            previous_json_write_flush_ms, 3
                        ),
                        "previous_rate_sleep": round(previous_rate_sleep_ms, 3),
                    },
                    "previous_iteration_timing_scope": "previous loop; excludes current row serialization/write",
                    "velocity_estimator": {
                        "use_learned_ve": self.use_learned_ve,
                        "model_loaded": self._ve_model is not None,
                        "history_steps": len(self._ve_hist),
                        "history_required_steps": VE_HIST_LEN,
                        "velocity_source": self._velocity_source,
                    },
                    "execution_diagnostics": self._diagnostics_snapshot(),
                    "observation": {
                        "raw": [round(float(value), 6) for value in obs],
                        "normalized": [round(float(value), 6) for value in obs_norm],
                    },
                    "system_health": runtime_health,
                    "recovery_mode": self._recovery_active,
                    "lidar": {
                        "received": self._lidar_recv,
                        "scan_age_s": (
                            round(time.time() - self._lidar_stamp, 4)
                            if self._lidar_stamp > 0.0
                            else None
                        ),
                        "min_clearance_m": (
                            round(float(self._lidar_min_clr), 4)
                            if self._lidar_recv
                            else None
                        ),
                        "min_front_m": (
                            round(float(self._lidar_min_front), 4)
                            if self._lidar_recv
                            else None
                        ),
                        "min_left_m": (
                            round(float(self._lidar_min_left), 4)
                            if self._lidar_recv
                            else None
                        ),
                        "min_right_m": (
                            round(float(self._lidar_min_right), 4)
                            if self._lidar_recv
                            else None
                        ),
                        "too_close_caution": (
                            bool(self._lidar_min_clr < 0.60)
                            if self._lidar_recv
                            else False
                        ),
                        "collision_alert": (
                            bool(self._lidar_min_clr < 0.22)
                            if self._lidar_recv
                            else False
                        ),
                        "sectors_36_m": (
                            [round(float(v), 3) for v in self._lidar_sectors_36]
                            if self._lidar_recv
                            else None
                        ),
                    },
                    "stamps": {
                        "imu": round(self._imu_stamp, 6),
                        "js": round(self._js_stamp, 6),
                        "scan": round(self._lidar_stamp, 6),
                        "imu_age_s": (
                            round(record_ros_time - self._imu_stamp, 6)
                            if self._imu_stamp > 0.0
                            else None
                        ),
                        "js_age_s": (
                            round(record_ros_time - self._js_stamp, 6)
                            if self._js_stamp > 0.0
                            else None
                        ),
                    },
                }
                if self._lidar_recv:
                    if self._lidar_min_clr < 0.60:
                        self._lidar_caution_steps += 1
                    if self._lidar_min_clr < 0.22:
                        self._lidar_collision_steps += 1
                log_data["latency_ms"]["record_build"] = round(
                    (time.perf_counter() - record_monotonic) * 1000.0, 3
                )
                self._enqueue_log(log_data)

            # Concise periodic console heartbeat every 3 seconds (e.g. 60 steps @ 20 Hz)
            if step % max(1, int(3 * self._ctrl_hz)) == 0:
                t_verbose_log = time.perf_counter()
                vx = self._lin_vel[0]
                roll_d = math.degrees(self._rpy[0])
                pitch_d = math.degrees(self._rpy[1])
                lidar_str = (
                    f" | clr={self._lidar_min_clr:.2f}m(F={self._lidar_min_front:.2f}m)"
                    + (
                        " [COLLISION!]"
                        if self._lidar_min_clr < 0.22
                        else (" [TOO CLOSE]" if self._lidar_min_clr < 0.60 else "")
                    )
                    if self._lidar_recv
                    else ""
                )
                rospy.loginfo(
                    f"[pug_rl] T={step/self._ctrl_hz:4.1f}s | step={step:4d} | "
                    f"R={roll_d:+5.1f}° P={pitch_d:+5.1f}° | "
                    f"vx={vx:+.2f} (cmd={self.cmd_vx:.2f},{self.cmd_vy:+.2f},{self.cmd_yaw:+.2f})"
                    f"{lidar_str} | "
                    f"ω={omega_blend/(2*math.pi):.2f}Hz inf={inference_ms:.1f}ms | "
                    f"sat={action_sat_frac:.0%} rec={self._recovery_active}"
                )
                previous_verbose_log_ms = (time.perf_counter() - t_verbose_log) * 1000.0
            else:
                previous_verbose_log_ms = 0.0

            t_rate_sleep = time.perf_counter()
            rate.sleep()
            previous_rate_sleep_ms = (time.perf_counter() - t_rate_sleep) * 1000.0

        control_loop_end_monotonic = time.perf_counter()

        # ── Safe Stop: Command neutral servo pose to prevent sudden collapse ──
        if not self.sim and self.board is not None:
            try:
                rospy.loginfo("[pug_rl] Commanding neutral stop pose...")
                stop_ctrl = np.zeros(12, dtype=np.float32)
                self._publish_joints(stop_ctrl)
                time.sleep(0.5)
            except Exception as e:
                rospy.logwarn(f"[pug_rl] Safe stop error: {e}")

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
                "experiment": {
                    "arm": self._arm_id,
                    "seed": self._seed,
                    "trial": self._trial,
                },
                "battery_voltage_mv_end": battery_mv_end,
                "wall_duration_s": control_loop_end_monotonic - t_run_monotonic,
                "loop_count": loop_index,
                "policy_step_count": step,
                "target_duration_reached": (
                    step >= max_policy_steps
                    or (control_loop_end_monotonic - t_run_monotonic)
                    >= self._run_duration_s
                ),
                "recovery_loop_count": recovery_loop_count,
                "lidar_summary": {
                    "lidar_received": self._lidar_recv,
                    "min_clearance_m_overall": (
                        round(float(self._lidar_min_overall), 4)
                        if math.isfinite(self._lidar_min_overall)
                        else None
                    ),
                    "too_close_caution_steps": self._lidar_caution_steps,
                    "collision_alert_steps": self._lidar_collision_steps,
                },
                "calf_clip_summary": {
                    leg: {
                        "lift_clipped_steps": int(cnts["lift"]),
                        "lift_clipped_frac": round(
                            float(cnts["lift"]) / max(1, step), 4
                        ),
                        "stance_clipped_steps": int(cnts["stance"]),
                        "stance_clipped_frac": round(
                            float(cnts["stance"]) / max(1, step), 4
                        ),
                    }
                    for leg, cnts in self._calf_clip_counts.items()
                },
                "last_json_encode_ms": previous_json_encode_ms,
                "last_json_write_flush_ms": previous_json_write_flush_ms,
                "last_rate_sleep_ms": previous_rate_sleep_ms,
            }
            self._enqueue_log(end_meta)
            if self._log_worker_stop is not None:
                self._log_worker_stop.set()
            if self._log_worker_thread is not None:
                self._log_worker_thread.join(timeout=1.0)
            if self._log_file and not self._log_file.closed:
                try:
                    self._log_file.flush()
                    self._log_file.close()
                except Exception:
                    pass

            rospy.loginfo(f"[pug_rl] ✅ Trial data logged cleanly to: {self._log_path}")

        # Note: trial auto-shutdown used during data/from_robot_raw is commented out for continuous locomotion
        # rospy.signal_shutdown("30s trial completed cleanly")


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
        if node is not None:
            if hasattr(node, "_log_worker_stop") and node._log_worker_stop is not None:
                node._log_worker_stop.set()
            if (
                hasattr(node, "_log_worker_thread")
                and node._log_worker_thread is not None
            ):
                node._log_worker_thread.join(timeout=1.0)
            if (
                hasattr(node, "_log_file")
                and node._log_file
                and not node._log_file.closed
            ):
                try:
                    node._log_file.flush()
                    node._log_file.close()
                    rospy.loginfo("[pug_rl] Telemetry JSON log closed.")
                except Exception:
                    pass

# EOF - v157--
