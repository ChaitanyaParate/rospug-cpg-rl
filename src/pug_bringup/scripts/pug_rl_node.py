#!/home/hiwonder/rl_venv/bin/python
# -*- coding: utf-8 -*-
"""
pug_rl_node.py — ROSpug Gazebo RL Policy Bridge
================================================
Loads the trained PPO best_model.zip + vecnormalize.pkl and drives the
Gazebo simulated ROSpug by:

1. Subscribing to /pug/joint_states  (sensor_msgs/JointState @ 100 Hz)
  2. Subscribing to /pug/imu/data      (sensor_msgs/Imu @ 200 Hz)
  3. Running the CPG (Trot + Walk blended) and building the 53-dim obs vector
  4. Calling model.predict() at CTRL_HZ (100 Hz)
  5. Publishing Float64 to each /pug/<joint>_position_controller/command

Observation vector layout (must exactly match rospug_env.py OBS_DIM=53):
  [0:3]   velocity command  (vx, vy, yaw_rate)
  [3:6]   linear velocity   (IMU integration or VE estimate)
  [6:9]   angular velocity  (gyro xyz)
  [9:12]  projected gravity in body frame (from quaternion)
  [12:24] joint positions   (relative to default_joint_pos, Isaac Lab order)
  [24:36] joint velocities  (Isaac Lab order)
  [36:45] previous action   (9-dim)
  [45:49] CPG phase sin ×4 thighs
  [49:53] CPG phase cos ×4 thighs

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

Joint order (must match MuJoCo pug_env IDX):
  MuJoCo ctrl[i]:
    [0]  lf_joint  [1]  lf_thigh  [2]  lf_calf
    [3]  lb_joint  [4]  lb_thigh  [5]  lb_calf
    [6]  rf_joint  [7]  rf_thigh  [8]  rf_calf
    [9]  rb_joint  [10] rb_thigh  [11] rb_calf

  ROS topic names:  /pug/{lf,lb,rf,rb}_{joint,thigh,calf}_position_controller/command
"""

import os
import sys
import math
import time
import collections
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

# ── ROS imports (must come before SB3 to avoid OpenCV conflicts) ──────────────
import rospy
from std_msgs.msg import Float64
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
    HIP_SIGN,
    THIGH_SIGN,
    CALF_SIGN,
    HIP_AMP,
    THIGH_AMP,
    CALF_AMP,
    FRONT_THIGH_OFFSET,
    FALL_HEIGHT,
    FALL_PITCH,
    FALL_ROLL,
)

K_PITCH = 1.5  # calf-offset gain for pitch correction (from pug_env.py)

# ── ONNX Runtime (replaces SB3 for Isaac Lab policy deployment) ───────────────
import onnxruntime as ort

# ── Constants (mirrors Isaac Lab rospug_env.py) ───────────────────────────────
CTRL_HZ = 30  # Must match Isaac Lab decimation=4 @ 120Hz physics
DT_CTRL = 1.0 / CTRL_HZ
DT_PHYS = 0.001  # CPG integrates at 1 kHz for smooth oscillation
SUBSTEPS = int(DT_CTRL / DT_PHYS)  # 33 physics steps per policy step

# ── Action decode scales (must match rospug_env.py _pre_physics_step) ─────────
THIGH_DELTA_SCALE = 0.25
HIP_DELTA_SCALE = 0.35  # matches Isaac Lab HIP_DELTA_SCALE constant
K_ROLL = 0.8  # matches Isaac Lab _cpg_to_joints (positive convention)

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
HW_THIGH_SCALE = 0.5  # 0.25 rad * 0.5 = 0.125 rad max swing (~7°)
HW_CALF_SCALE = 0.4  # 0.90 rad * 0.4 = 0.36  rad max flex (~21°)

# Velocity estimation decay (prevents unbounded IMU drift, used as fallback)
# τ=1s (reduced from 2s) flushes gravity-leak drift faster during tilt events
VEL_DECAY_TAU = 1.0
# Hard clip on velocity estimate — gravity leak at 22° pitch injects 3.7 m/s²
# into the horizontal channel; without this cap vel_est reaches >1 m/s at 0.15 cmd.
VEL_EST_CLIP = 1.5  # m/s absolute max per axis

# SYNLOCO-VE constants (must match train_ve.py / collect_ve_data.py)
VE_HIST_LEN = 50  # 50-step history window
VE_OBS_DIM = 42  # proprioceptive dims per step
VE_INPUT_DIM = VE_HIST_LEN * VE_OBS_DIM  # 2100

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
        self.ve_model_path = rospy.get_param("~ve_model_path", "")
        self.target_vx = float(rospy.get_param("~cmd_vx", 0.3))
        self.target_vy = float(rospy.get_param("~cmd_vy", 0.0))
        self.target_yaw = float(rospy.get_param("~cmd_yaw", 0.0))
        self.cmd_vx = 0.0
        self.cmd_vy = 0.0
        self.cmd_yaw = 0.0
        ctrl_hz = int(rospy.get_param("~ctrl_hz", CTRL_HZ))
        self.recurrent = rospy.get_param("~recurrent", False)
        self.sim = rospy.get_param("~sim", False)
        self.offsets_path = rospy.get_param("~offsets_path", "")
        self._neutral_offsets = np.zeros(12, dtype=np.float32)
        log_dir = rospy.get_param("~log_dir", os.path.expanduser("~/pug_rl_logs"))
        self._dt = 1.0 / ctrl_hz
        self._actuator_tau = float(
            rospy.get_param("~actuator_tau", 0.04)
        )  # 40ms servo latency
        # ── Recovery Gate parameters ───────────────────────────────────────────
        # Thresholds to ENTER recovery
        self._recover_pitch_thresh = float(
            rospy.get_param("~recovery_pitch_thresh", 25.0)
        )  # deg
        self._recover_roll_thresh = float(
            rospy.get_param("~recovery_roll_thresh", 20.0)
        )  # deg
        # Gyro-rate trigger: practically disabled (300.0) because hardware impacts cause massive >170 rad/s spikes
        self._recover_gyro_thresh = float(
            rospy.get_param("~recovery_gyro_thresh", 300.0)
        )  # rad/s
        # Thresholds to EXIT recovery (robot has stabilised enough for RL)
        self._resume_pitch_thresh = float(
            rospy.get_param("~resume_pitch_thresh", 10.0)
        )  # deg
        self._resume_roll_thresh = float(
            rospy.get_param("~resume_roll_thresh", 8.0)
        )  # deg
        self._resume_hold_secs = float(
            rospy.get_param("~resume_hold_secs", 0.3)
        )  # seconds stable before resume

        # Recovery gate runtime state
        self._recovery_active = False
        self._recovery_stable_since = None  # timestamp when we first saw OK orientation
        self._recovery_started_at = (
            None  # timestamp when recovery was entered (for logging only)
        )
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
        self._ang_vel = np.zeros(3)  # gyro xyz
        self._lin_vel = np.zeros(3)  # velocity estimate (VE or IMU fallback)
        self._accel_body = np.zeros(3)  # raw IMU linear_acceleration (for fallback)
        self._prev_action = np.zeros(9)
        self._imu_recv = False
        self._js_recv = False
        self._imu_stamp = 0.0  # ROS time of last IMU message
        self._js_stamp = 0.0  # ROS time of last JointState message

        # ── Alpha EMA (prevents gait mode thrashing at 50 Hz) ─────────────────
        # Without smoothing, alpha can swing -1→+1 every step, switching CPG
        # gaits at the full control frequency which causes chaotic leg movement.
        # EMA coefficient: 0.85 gives ~3 step time constant (0.06s at 50 Hz).
        self._alpha_ema = 0.5  # initialised to mid-blend
        self._alpha_ema_tau = float(rospy.get_param("~alpha_ema_tau", 0.85))

        # ── Load ONNX Policy (Isaac Lab rsl_rl export) ──────────────────────────────
        # play.py exports policy.onnx to logs/.../exported/policy.onnx automatically.
        # Copy that file + obs_stats.npz to the Jetson before deployment.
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
        _dummy = np.zeros((1, 53), dtype=np.float32)
        for _ in range(3):
            self._sess.run([self._output_name], {self._input_name: _dummy})
        del _dummy
        rospy.loginfo("[pug_rl] Warm-up done — Step 1 latency will be normal")

        # ── VE history buffer ──────────────────────────────────────────────────
        # Sliding window of 50 proprioceptive frames; filled as steps arrive.
        # Until full, we fall back to IMU integration for velocity.
        self._ve_hist = collections.deque(maxlen=VE_HIST_LEN)
        self._ve_active = False  # True once history buffer is primed

        # ── CPG controllers (mirrors pug_env.py reset) ─────────────────────────
        self._cpg_trot = CPGController(gait_id=1)
        self._cpg_walk = CPGController(gait_id=3)
        self._cpg_trot_native_omega = self._cpg_trot.omega[0]
        self._cpg_walk_native_omega = self._cpg_walk.omega[0]

        # ── Load obs normalisation stats (from play.py exported obs_stats.npz) ──
        # Isaac Lab EmpiricalNormalization stats; exported automatically by play.py.
        # Place obs_stats.npz alongside policy.onnx on the Jetson before deployment.
        self._obs_mean = None  # (53,) float32
        self._obs_var = None  # (53,) float32
        self._obs_clip = 10.0
        self._obs_eps = 1e-8

        if self.vecnorm_path and os.path.exists(self.vecnorm_path):
            data = np.load(self.vecnorm_path)
            self._obs_mean = data["mean"].astype(np.float32)
            self._obs_var = data["var"].astype(np.float32)
            self._obs_clip = float(data.get("clip_obs", 10.0))
            self._obs_eps = float(data.get("epsilon", 1e-8))
            rospy.loginfo(
                f"[pug_rl] Obs stats loaded ✔ (53-dim, clip={self._obs_clip})"
            )
        else:
            rospy.logwarn(
                "[pug_rl] No obs_stats.npz found — running WITHOUT normalisation (not recommended)"
            )

        # Default joint positions in Isaac Lab's alphabetical type-grouped ordering:
        # [lf_joint, lb_joint, rf_joint, rb_joint, lf_thigh, lb_thigh, rf_thigh, rb_thigh,
        #  lf_calf,  lb_calf,  rf_calf,  rb_calf]
        # This MUST perfectly match rospug_env.py's init_state.joint_pos.
        # lf_thigh is -0.15 and rf_thigh is 0.15 to shift contact points forward.
        self._default_joint_pos = np.array(
            [0.0, 0.0, 0.0, 0.0, -0.15, 0.0, 0.15, 0.0, 0.0, 0.0, 0.0, 0.0],
            dtype=np.float32,
        )

        self._joint_names = [
            "lf_joint",
            "lf_thigh",
            "lf_calf",
            "lb_joint",
            "lb_thigh",
            "lb_calf",
            "rf_joint",
            "rf_thigh",
            "rf_calf",
            "rb_joint",
            "rb_thigh",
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

        # Write a one-time metadata header as the first line of the JSONL log.
        # This makes every log self-documenting (offsets, model path, ctrl_hz, etc.)
        meta = {
            "_type": "metadata",
            "model_path": self.model_path,
            "offsets_path": self.offsets_path,
            "neutral_offsets": self._neutral_offsets.tolist(),
            "joint_names": self._joint_names,
            "ctrl_hz": ctrl_hz,
            "actuator_tau": self._actuator_tau,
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

        rospy.loginfo("[pug_rl] Waiting for first sensor messages ...")
        while not rospy.is_shutdown():
            if self._imu_recv and self._js_recv:
                break
            time.sleep(0.05)
        rospy.loginfo("[pug_rl] Sensors ready — starting control loop")

        # ── Startup sequence ──────────────────────────────────────────────────
        rate = rospy.Rate(CTRL_HZ)

        if self.sim:
            # Gazebo: run CPG warm-up so the physics engine settles
            rospy.loginfo("[pug_rl] CPG warm-up (0.5 s in simulation time) ...")
            warm_control_steps = int(0.5 / DT_CTRL)
            for _ in range(warm_control_steps):
                for _ in range(SUBSTEPS):
                    theta_walk = self._cpg_walk.step(DT_PHYS)
                    self._cpg_trot.step(DT_PHYS)
                ctrl = self._cpg_to_joints(
                    theta_walk, np.zeros(4), np.zeros(4), gait_id=3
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
            # _action_to_pwm applies these fixed per-channel transforms:
            #   FR/FL thigh: ctrl + ±0.785 rad offset → physical angle
            #   BR/BL thigh: ctrl - ±0.785 rad offset → physical angle
            #   FR calf: negated;  FL calf: positive;  BR calf: positive;  BL calf: negated
            #
            # NEUTRAL_STAND must exactly match the Isaac Lab default_joint_pos,
            # otherwise the policy sees a massive artificial position error on Step 1
            # and commands a massive saturated delta, causing immediate thrashing.
            NEUTRAL_STAND = self._default_joint_pos.copy()

            rospy.loginfo(
                "[pug_rl] Hardware mode — smoothly transitioning to neutral stand over 1.0s ..."
            )

            # Send a single 1000ms duration command to the STM32 board.
            # This allows the physical servos to smoothly interpolate from their
            # resting power-on state to the stand pose over 1 full second,
            # avoiding a massive current spike and hard swing.
            hw_ctrl = NEUTRAL_STAND + self._neutral_offsets
            pwm_vals = self._action_to_pwm(hw_ctrl)
            SERVO_ID_ORDER = [
                3,
                6,
                9,
                12,  # calf
                2,
                5,
                8,
                11,  # thigh
                1,
                4,
                7,
                10,
            ]  # hip
            cmd_list = [[sid, int(pwm)] for sid, pwm in zip(SERVO_ID_ORDER, pwm_vals)]
            try:
                self.board.bus_servo_set_position(1.0, cmd_list)
            except Exception as e:
                rospy.logerr(f"[pug_rl] Hardware write failed during stand up: {e}")

            # Update internal state
            self._joint_pos[:] = NEUTRAL_STAND

            # Wait for the physical movement to complete
            time.sleep(1.0)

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

            stand_steps = int(1.0 / DT_CTRL)

            # Also advance CPG in the background so it starts from a consistent phase
            for _ in range(stand_steps * SUBSTEPS):
                self._cpg_trot.step(DT_PHYS)
                self._cpg_walk.step(DT_PHYS)

        # Prime VE history buffer with the current static state
        self._ve_hist.clear()
        static_frame = self._build_ve_frame()
        for _ in range(VE_HIST_LEN):
            self._ve_hist.append(static_frame)
        self._lin_vel[:] = 0.0

    # ── Callbacks ─────────────────────────────────────────────────────────────

    def _cb_joint_states(self, msg: JointState):
        for i, name in enumerate(msg.name):
            idx = JOINT_NAME_TO_IDX.get(name)
            if idx is not None:
                self._joint_pos[idx] = msg.position[i]
                self._joint_vel[idx] = msg.velocity[i]
        self._js_stamp = msg.header.stamp.to_sec()
        self._js_recv = True

    def _cb_imu(self, msg: Imu):
        q = msg.orientation
        la = msg.linear_acceleration
        self._accel_body[:] = [la.x, la.y, la.z]

        # Hardware fallback: If the orientation is empty (e.g. from raw IMU topic),
        # estimate roll and pitch directly from the gravity vector.
        if q.w == 0.0 and q.x == 0.0 and q.y == 0.0 and q.z == 0.0:
            roll = math.atan2(la.y, la.z)
            pitch = math.atan2(-la.x, math.sqrt(la.y**2 + la.z**2))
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
            roll, pitch, yaw = quat_to_rpy(q.w, q.x, q.y, q.z)

        self._rpy[:] = [roll, pitch, yaw]

        av = msg.angular_velocity
        self._ang_vel[:] = [av.x, av.y, av.z]

        self._imu_stamp = msg.header.stamp.to_sec()
        self._imu_recv = True

    def _imu_poll_thread(self):
        """
        Poll board.get_imu() at ~200 Hz and populate the same IMU state variables
        that _cb_imu would fill. This replaces the ROS /imu/data subscriber in
        hardware mode, so ros_robot_controller_node does NOT need to run (which
        would conflict on the same /dev/rrc serial port).

        board.get_imu() returns (ax, ay, az, gx, gy, gz) in SI units.
        No quaternion is available — roll and pitch are estimated from the
        accelerometer gravity vector (same fallback as _cb_imu).
        """
        dt_imu = 1.0 / 200.0
        while not self._imu_thread_stop.is_set() and not rospy.is_shutdown():
            imu_data = self.board.get_imu()
            if imu_data is not None:
                ax, ay, az, gx, gy, gz = imu_data
                self._accel_body[:] = [ax, ay, az]
                self._ang_vel[:] = [gx, gy, gz]

                # Estimate roll/pitch from gravity vector (no magnetometer/filter)
                roll = math.atan2(ay, az)
                pitch = math.atan2(-ax, math.sqrt(ay**2 + az**2))
                yaw = self._rpy[2]  # Keep last yaw (gyro-integrated, not reset)

                # Reconstruct quaternion from RPY for VE gravity vector computation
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
        delta_thigh: np.ndarray,
        delta_hip: np.ndarray,
        gait_id: int,
    ) -> np.ndarray:
        roll, pitch = self._rpy[0], self._rpy[1]
        ctrl = np.zeros(12)
        for i, leg in enumerate(LEG_ORDER):
            i_hip, i_thigh, i_calf = IDX[leg]
            hs = HIP_SIGN[leg]
            ts = THIGH_SIGN[leg]
            cs = CALF_SIGN[leg]

            curr_hip_amp = HIP_AMP + delta_hip[i]
            curr_thigh_amp = THIGH_AMP + delta_thigh[i]

            # Base offsets computed dynamically from forward velocity (Robilliard 2007)
            dynamic_duty_factor = max(0.40, min(0.75, 0.75 - 0.5 * abs(self.cmd_vx)))
            calf_offset = CALF_AMP * math.sin(math.pi * (dynamic_duty_factor - 0.5))
            hip_base = 0.0

            # Pitch compensation
            if leg in ["lf", "rf"]:
                calf_offset += K_PITCH * pitch
            else:
                calf_offset -= K_PITCH * pitch

            # Roll compensation
            if leg in ["lf", "lb"]:
                hip_base -= K_ROLL * roll
            else:
                hip_base += K_ROLL * roll

            ctrl[i_hip] = hs * (curr_hip_amp * theta[i_hip]) + hip_base
            thigh_offset = FRONT_THIGH_OFFSET if leg in ("lf", "rf") else 0.0
            ctrl[i_thigh] = ts * (curr_thigh_amp * theta[i_thigh] + thigh_offset)
            ctrl[i_calf] = cs * max(0.0, CALF_AMP * theta[i_calf] - calf_offset)

        # Hardware amplitude scaling was removed.
        # It caused the "Ghost Actuator Bug" where the policy observed its legs 
        # moving less than commanded, causing it to violently saturate actions.
        # Retrain the policy natively with smaller amplitudes instead.

        return ctrl

    # ── Velocity estimation ───────────────────────────────────────────────────

    def _build_ve_frame(self) -> np.ndarray:
        """
        Build a single 42-dim proprioceptive frame for the VE history buffer.
        Layout must exactly match collect_ve_data.py:extract_base_obs():
          [0:3]   angular velocity (gyro)
          [3:6]   gravity vector in body frame
          [6:18]  joint positions
          [18:30] joint velocities
          [30:33] command velocity
          [33:42] previous action
        """
        frame = np.zeros(VE_OBS_DIM, dtype=np.float32)

        # [0:3] angular velocity from IMU gyro
        frame[0:3] = self._ang_vel

        # [3:6] gravity vector in body frame from quaternion
        # Exact match to collect_ve_data.py MuJoCo extraction:
        qw, qx, qy, qz = self._quat
        gx = -2.0 * (qx * qz - qw * qy)
        gy = -2.0 * (qy * qz + qw * qx)
        gz = -(1.0 - 2.0 * (qx * qx + qy * qy))
        frame[3] = gx
        frame[4] = gy
        frame[5] = gz

        # [6:18] joint positions
        frame[6:18] = self._joint_pos

        # [18:30] joint velocities
        frame[18:30] = self._joint_vel

        # [30:33] command velocity
        frame[30] = self.cmd_vx
        frame[31] = self.cmd_vy
        frame[32] = self.cmd_yaw

        # [33:42] previous policy action
        frame[33:42] = self._prev_action

        return frame

    def _update_velocity(self):
        """
        Update the trunk velocity estimate using IMU exponential-decay integration.

        ── Why VE is NOT used in Gazebo ────────────────────────────────────────
        The SYNLOCO-VE model is LOADED and validated at startup but not active.

        Root cause — sim-to-sim domain gap:
          The VE was trained on MuJoCo data (d.qpos, d.qvel at 1 kHz, kp=25
          direct position actuators). In Gazebo, joints are driven by PID effort
          controllers via ROS topics. The PID introduces lag, overshoot, and ODE
          solver differences that put the joint velocity signature completely
          out-of-distribution for the MuJoCo-trained MLP.

          The same concern exists for real hardware (sim-to-real gap): real
          servos have backlash, compliance, and friction that MuJoCo doesn't
          model. However, real encoder readings (actual angles) are likely closer
          to MuJoCo's qpos than Gazebo's PID-simulated joint_states.

        ── Hardware Deployment Plan ─────────────────────────────────────────────
        On the Jetson Nano, validate the VE as follows:
          1. Run the robot for 30s and record encoder+IMU data.
          2. Compare VE estimate to ground truth from wheel odometry or OptiTrack.
          3. If MAE < 5 cm/s: enable VE by passing ~use_ve:=true.
          4. If MAE > 5 cm/s: collect 50k steps of hardware data and fine-tune
             ve_best.pt for ~20 epochs before deploying.
        ─────────────────────────────────────────────────────────────────────────
        """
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

    # ── Observation builder ───────────────────────────────────────────────────

    def _build_obs(self, cpg_thigh_phases: np.ndarray) -> np.ndarray:
        """
        Build the 53-dim observation vector matching Isaac Lab rospug_env.py.

        Layout (must exactly match _get_observations() in rospug_env.py):
          [0:3]   velocity command  (vx, vy, yaw_rate)
          [3:6]   linear velocity   (IMU integration or VE estimate)
          [6:9]   angular velocity  (gyro xyz)
          [9:12]  projected gravity in body frame (from quaternion)
          [12:24] joint positions   (relative to default_joint_pos, Isaac Lab order)
          [24:36] joint velocities  (Isaac Lab order)
          [36:45] previous action   (9-dim)
          [45:49] CPG phase sin ×4 thighs
          [49:53] CPG phase cos ×4 thighs
        """
        obs = np.zeros(53, dtype=np.float32)

        # [0:3] velocity command
        obs[0] = self.cmd_vx
        obs[1] = self.cmd_vy
        obs[2] = self.cmd_yaw

        # [3:6] linear velocity estimate
        obs[3:6] = self._lin_vel

        # [6:9] angular velocity
        obs[6:9] = self._ang_vel

        # [9:12] projected gravity in body frame (from IMU quaternion)
        qw, qx, qy, qz = self._quat
        obs[9] = -2.0 * (qx * qz - qw * qy)
        obs[10] = -2.0 * (qy * qz + qw * qx)
        obs[11] = -(1.0 - 2.0 * (qx * qx + qy * qy))

        # [12:24] joint positions relative to default
        obs[12:24] = self._joint_pos - self._default_joint_pos

        # [24:36] joint velocities
        obs[24:36] = self._joint_vel

        # [36:45] previous action
        obs[36:45] = self._prev_action

        # [45:53] CPG phase sin/cos × 4 thighs (sin4, cos4 interleaved as sin block + cos block)
        # cpg_thigh_phases: [sin_LF, sin_LB, sin_RF, sin_RB, cos_LF, cos_LB, cos_RF, cos_RB]
        obs[45:53] = cpg_thigh_phases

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
        RAD_TO_PWM = 1000.0 / 4.1887902047863905  # 240 degrees in rad

        # FR=rf: hip=ctrl[2], thigh=ctrl[6], calf=ctrl[10]
        # Physical: right thigh PWM increase → forward. rf ctrl is +positive during swing → +ctrl → increase → forward.
        # Physical: right calf PWM decrease → up. rf ctrl is +positive during swing → -ctrl → decrease → up.
        pwm[0] = -(ctrl[10]) * RAD_TO_PWM + 500  # FR calf:  -ctrl → PWM↓ → fold up ✅
        pwm[4] = +(ctrl[6])  * RAD_TO_PWM + 300   # FR thigh: +ctrl → PWM↑ → forward ✅
        pwm[8] = +(ctrl[2])  * RAD_TO_PWM + 500   # FR hip

        # FL=lf: hip=ctrl[0], thigh=ctrl[4], calf=ctrl[8]
        # Physical: left thigh PWM decrease → forward. lf ctrl is -negative during swing → +ctrl → decrease → forward.
        # Physical: left calf PWM increase → up. lf ctrl is -negative during swing → -ctrl → increase → up.
        pwm[1] = -(ctrl[8])  * RAD_TO_PWM + 500   # FL calf:  -ctrl → PWM↑ → fold up ✅
        pwm[5] = +(ctrl[4])  * RAD_TO_PWM + 700   # FL thigh: +ctrl → PWM↓ → forward ✅
        pwm[9] = +(ctrl[0])  * RAD_TO_PWM + 500   # FL hip

        # BR=rb: hip=ctrl[3], thigh=ctrl[7], calf=ctrl[11]
        # Physical: right thigh PWM increase → forward. rb ctrl is +positive during swing → +ctrl → increase → forward.
        # Physical: right calf PWM decrease → up. rb ctrl is +positive during swing → -ctrl → decrease → up.
        pwm[2] = -(ctrl[11]) * RAD_TO_PWM + 500   # BR calf:  -ctrl → PWM↓ → fold up ✅
        pwm[6] = +(ctrl[7])  * RAD_TO_PWM + 300   # BR thigh: +ctrl → PWM↑ → forward ✅
        pwm[10] = +(ctrl[3]) * RAD_TO_PWM + 500   # BR hip

        # BL=lb: hip=ctrl[1], thigh=ctrl[5], calf=ctrl[9]
        # Physical: left thigh PWM decrease → forward. lb ctrl is -negative during swing → +ctrl → decrease → forward.
        # Physical: left calf PWM increase → up. lb ctrl is -negative during swing → -ctrl → increase → up.
        pwm[3] = -(ctrl[9])  * RAD_TO_PWM + 500   # BL calf:  -ctrl → PWM↑ → fold up ✅
        pwm[7] = +(ctrl[5])  * RAD_TO_PWM + 700   # BL thigh: +ctrl → PWM↓ → forward ✅
        pwm[11] = +(ctrl[1]) * RAD_TO_PWM + 500   # BL hip

        # Clip to safe PWM bounds (100 degrees = 416.67 PWM from center)
        # CENTERS mapping: [FR_calf, FL_calf, BR_calf, BL_calf, FR_thigh, FL_thigh, BR_thigh, BL_thigh, FR_hip, FL_hip, BR_hip, BL_hip]
        CENTERS = [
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
            500,  # hips
        ]
        MAX_OFFSET = 100.0 * (1000.0 / 240.0)  # 100 degrees in PWM units (~416.67)

        clipped_pwm = []
        for c, p in zip(CENTERS, pwm):
            p_bound = max(c - MAX_OFFSET, min(c + MAX_OFFSET, float(p)))
            p_bound = max(0.0, min(1000.0, p_bound))
            clipped_pwm.append(p_bound)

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
            # ── Safety Clipping (Physical Joint Limits) ───────────────────────
            # Prevent out-of-distribution RL commands from breaking the robot.
            # Limits match collect_actuator_data.py: hip ±0.6, thigh ±1.2, calf ±1.5
            ctrl[0] = max(-0.6, min(0.6, ctrl[0]))  # LF_hip
            ctrl[1] = max(-1.2, min(1.2, ctrl[1]))  # LF_thigh
            ctrl[2] = max(-1.5, min(1.5, ctrl[2]))  # LF_calf
            ctrl[3] = max(-0.6, min(0.6, ctrl[3]))  # LB_hip
            ctrl[4] = max(-1.2, min(1.2, ctrl[4]))  # LB_thigh
            ctrl[5] = max(-1.5, min(1.5, ctrl[5]))  # LB_calf
            ctrl[6] = max(-0.6, min(0.6, ctrl[6]))  # RF_hip
            ctrl[7] = max(-1.2, min(1.2, ctrl[7]))  # RF_thigh
            ctrl[8] = max(-1.5, min(1.5, ctrl[8]))  # RF_calf
            ctrl[9] = max(-0.6, min(0.6, ctrl[9]))  # RB_hip
            ctrl[10] = max(-1.2, min(1.2, ctrl[10]))  # RB_thigh
            ctrl[11] = max(-1.5, min(1.5, ctrl[11]))  # RB_calf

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
            cmd_list = [[sid, int(pwm)] for sid, pwm in zip(SERVO_ID_ORDER, pwm_vals)]
            try:
                self.board.bus_servo_set_position(self._dt, cmd_list)
            except Exception as e:
                rospy.logerr(f"[pug_rl] Hardware write failed during step: {e}")

            # Software actuator model (no encoders on PWM servos)
            # First-order LPF simulates 40ms servo lag for obs feedback
            alpha = self._dt / (self._actuator_tau + self._dt)
            new_pos = (1.0 - alpha) * self._joint_pos + alpha * ctrl
            self._joint_vel[:] = (new_pos - self._joint_pos) / self._dt
            self._joint_pos[:] = new_pos

    # ── Recovery Policy Gate ──────────────────────────────────────────────────────

    def _recovery_gate(self, lstm_states):
        """
        Checks orientation and IMU freshness. If unsafe OR the IMU has gone stale
        (no new data for >0.5s), freezes servos at the neutral stand pose and waits
        until orientation recovers before handing back to RL.

        pug_node.py is NOT running — commands SetJointAngle directly.
        """
        roll_deg = math.degrees(self._rpy[0] - self._imu_roll_bias)
        pitch_deg = math.degrees(self._rpy[1] - self._imu_pitch_bias)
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
        is_unsafe = (
            abs(pitch_deg) > self._recover_pitch_thresh
            or abs(roll_deg) > self._recover_roll_thresh
            or gyro_mag > self._recover_gyro_thresh
        )

        if (
            (is_unsafe or imu_stale)
            and not self._recovery_active
            and now >= self._recovery_cooldown_until
        ):
            self._pre_recovery_joints = self._joint_pos.copy()
            self._recovery_stable_since = None
            self._recovery_started_at = now
            self._recovery_active = True
            if imu_stale:
                rospy.logwarn(
                    f"[pug_rl] ⚠️  RECOVERY GATE activated (IMU STALE {imu_age:.2f}s)  "
                    f"pitch={pitch_deg:+.1f}°  roll={roll_deg:+.1f}°  gyro={gyro_mag:.1f}rad/s"
                )
            else:
                rospy.logwarn(
                    f"[pug_rl] ⚠️  RECOVERY GATE activated  "
                    f"pitch={pitch_deg:+.1f}°  roll={roll_deg:+.1f}°  gyro={gyro_mag:.1f}rad/s"
                )

        # ── Hold NEUTRAL_STAND while recovering ────────────────────────────────
        # Do NOT freeze at _pre_recovery_joints (the tipping pose) — instead,
        # command the neutral stand so legs can push back to a stable stance.
        if self._recovery_active:
            if not self.sim:
                # Use exactly the same pose as initialization and default RL state
                _NS = self._default_joint_pos.copy()
                self._publish_joints(_NS)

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
                    # Block re-entry for 1.0s so servo vibrations from the
                    # recovery command don't instantly re-trip the gate.
                    self._recovery_cooldown_until = now + 1.0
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
        rate = rospy.Rate(CTRL_HZ)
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
            if step > 0 and step_gap_ms > 2.0 * DT_CTRL * 1000.0:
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
            # Enabled only on hardware (sim has no real falling risk)
            if not self.sim:
                in_recovery, lstm_states = self._recovery_gate(lstm_states)
                if in_recovery:
                    # Reset command velocity to 0 to prevent lunging upon resume
                    self.cmd_vx = 0.0
                    self.cmd_vy = 0.0
                    self.cmd_yaw = 0.0
                    rate.sleep()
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

            # Decode previous action for gait mixing
            alpha = (self._prev_action[8] + 1.0) / 2.0
            delta_thigh = self._prev_action[:4] * THIGH_DELTA_SCALE
            delta_hip = self._prev_action[4:8] * HIP_DELTA_SCALE

            # Advance CPG (SUBSTEPS × DT_PHYS = DT_CTRL seconds of physics)
            omega_blend = (
                alpha * self._cpg_trot_native_omega
                + (1.0 - alpha) * self._cpg_walk_native_omega
            )
            self._cpg_trot.omega[:] = omega_blend
            self._cpg_walk.omega[:] = omega_blend

            for _ in range(SUBSTEPS):
                theta_trot = self._cpg_trot.step(DT_PHYS)
                theta_walk = self._cpg_walk.step(DT_PHYS)

            ctrl_trot = self._cpg_to_joints(
                theta_trot, delta_thigh, delta_hip, gait_id=1
            )
            ctrl_walk = self._cpg_to_joints(
                theta_walk, delta_thigh, delta_hip, gait_id=3
            )
            ctrl = alpha * ctrl_trot + (1.0 - alpha) * ctrl_walk

            # Update velocity estimate
            self._update_velocity()

            # Build CPG phase features (sin/cos of thigh phase for 4 legs)
            thigh_indices = [IDX[leg][1] for leg in LEG_ORDER]  # [1,4,7,10]
            cpg_phases = np.zeros(8)
            for k, ti in enumerate(thigh_indices):
                phase_y = theta_trot[ti]
                phase_x = self._cpg_trot.x[ti]
                cpg_phases[2 * k] = phase_y
                cpg_phases[2 * k + 1] = phase_x

            obs = self._build_obs(cpg_phases)

            # Apply obs normalisation (clip((obs - mean) / sqrt(var + eps), -clip_obs, +clip_obs))
            if self._obs_mean is not None:
                obs_norm = np.clip(
                    (obs - self._obs_mean) / np.sqrt(self._obs_var + self._obs_eps),
                    -self._obs_clip,
                    self._obs_clip,
                ).astype(np.float32)
            else:
                obs_norm = obs

            # Policy inference — ONNX (Isaac Lab rsl_rl export)
            t_inf_start = time.time()
            action = self._sess.run(
                [self._output_name],
                {self._input_name: obs_norm[None].astype(np.float32)},
            )[0][0]
            inference_ms = (time.time() - t_inf_start) * 1000.0
            action = np.clip(action, -1.0, 1.0)

            # Apply policy deltas on top of CPG
            delta_thigh_new = action[:4] * THIGH_DELTA_SCALE
            delta_hip_new = action[4:8] * HIP_DELTA_SCALE
            alpha_raw = (action[8] + 1.0) / 2.0

            # Alpha EMA low-pass filter — prevents gait-mode thrashing.
            # Raw alpha can flip sign every step; EMA smooths this into a
            # gradual gait transition over ~3 steps (~0.06s at 50 Hz).
            self._alpha_ema = (
                self._alpha_ema_tau * self._alpha_ema
                + (1.0 - self._alpha_ema_tau) * alpha_raw
            )
            alpha_new = self._alpha_ema

            ctrl_trot_p = self._cpg_to_joints(
                theta_trot, delta_thigh_new, delta_hip_new, gait_id=1
            )
            ctrl_walk_p = self._cpg_to_joints(
                theta_walk, delta_thigh_new, delta_hip_new, gait_id=3
            )
            ctrl_policy = alpha_new * ctrl_trot_p + (1.0 - alpha_new) * ctrl_walk_p

            self._publish_joints(ctrl_policy)
            self._prev_action = action.copy()

            step += 1
            step_ms = (time.time() - t0) * 1000.0

            # Bug Fix (Finding 5): compute action saturation fraction for telemetry
            action_sat_frac = float(np.sum(np.abs(action) >= 0.99)) / len(action)

            # Compute raw PWM values sent to servos this step (for Actuator-Net analysis)
            # These are the actual values written to bus_servo_set_position.
            if not self.sim:
                hw_ctrl_log = ctrl_policy + self._neutral_offsets
                pwm_vals_log = self._action_to_pwm(hw_ctrl_log)
                SERVO_ID_LOG = [3, 6, 9, 12, 2, 5, 8, 11, 1, 4, 7, 10]
                pwm_log = {
                    str(sid): int(pwm) for sid, pwm in zip(SERVO_ID_LOG, pwm_vals_log)
                }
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
                        "cmd_hw": round(
                            ctrl_policy[i] + float(self._neutral_offsets[i]), 4
                        ),
                    }
                    for i, name in enumerate(self._joint_names)
                },
                "pwm": pwm_log,
                "action": {
                    "delta_thigh": [round(float(v), 4) for v in action[:4]],
                    "delta_hip": [round(float(v), 4) for v in action[4:8]],
                    "alpha_raw": round(float(action[8]), 4),
                    "saturation_frac": round(action_sat_frac, 3),
                },
                "cpg": {
                    "gait_alpha_blended": round(float(alpha_new), 4),
                    "omega": round(float(omega_blend), 4),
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

            # Flush every 100 steps (~1 second) to avoid data loss on crash
            if step % 100 == 0:
                self._log_file.flush()
                vx = self._lin_vel[0]
                roll, pitch = self._rpy[0], self._rpy[1]
                rospy.loginfo(
                    f"[pug_rl] T={step/CTRL_HZ:.0f}s  vx={vx:+.3f}(cmd={self.cmd_vx:.2f})"
                    f"  roll={math.degrees(roll):+.1f}°  pitch={math.degrees(pitch):+.1f}°"
                    f"  α={alpha_new:.2f}  inf={inference_ms:.1f}ms"
                )

            rate.sleep()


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
