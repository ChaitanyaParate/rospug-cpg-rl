"""
pug_env.py — ROSpug Gymnasium Environment
==========================================
CPG-modulation PPO training environment for the Hiwonder ROSpug quadruped.

Architecture (PMTG — Bellegarda & Ijspeert 2022):
    - CPG layer  : 12-oscillator Hopf network generating baseline joint targets
    - Residual RL: PPO policy outputs Δthigh_amp and Δhip_amp per leg,
                   modulating CPG oscillator setpoints directly (NOT raw joint angles)
    - Physics    : MuJoCo position actuators kp=25 (matches real serial bus servos)
    - IMU        : k_pitch=1.5 and k_roll=-0.4 active during training
                   (see pug_rl/README.md §Pre-Training Open Questions for rationale)

Action space (8-dim)  — Phase 1:
    [0:4]  Δthigh_amp per leg  [lf, lb, rf, rb]  ∈ [-1,1], scaled by THIGH_DELTA_SCALE
    [4:8]  Δhip_amp   per leg  [lf, lb, rf, rb]  ∈ [-1,1], scaled by HIP_DELTA_SCALE
    Phase 2 (later): add Δω (dim 9) once Phase 1 converges.

Observation space (64-dim):
    [0:3]   base RPY (roll, pitch, yaw)            — 3
    [3:6]   base angular velocity                  — 3
    [6:9]   base linear velocity                   — 3
    [9:21]  joint positions (12)                   — 12
    [21:33] joint velocities (12)                  — 12
    [33:41] previous action (8)                    — 8
    [41:44] command velocity (vx, vy, yaw_rate)    — 3
    [44:56] LiDAR 12 sectors (min of 5 sub-rays each) — 12
    [56:64] CPG thigh phase  sin/cos × 4 legs      — 8

Reward (per-step, composite):
    + Linear velocity tracking   (exponential kernel)
    + Angular velocity tracking  (exponential kernel)
    + Alive bonus
    - Roll penalty               (quadratic, W_ROLL=-2.0 — see experimental basis)
    - Pitch penalty              (quadratic, lighter — k_pitch handles most of this)
    - Torque penalty             (L2)
    - Action rate penalty        (smoothness)
    - Foot slip penalty
    - Termination penalty

Termination:
    height < FALL_HEIGHT  OR  |pitch| > FALL_PITCH  OR  |roll| > FALL_ROLL
    OR  steps >= MAX_STEPS (1500 = 15 s, chosen to exceed the 14 s right-split
    settling transient measured in E-nodist experiments)

Usage:
    env = PugEnv()
    obs, info = env.reset()
    obs, reward, terminated, truncated, info = env.step(action)  # action ∈ ℝ⁸
"""
# ── Part 1 / 10 : imports & path setup ─────────────────────────────────────────
import os
import math
import collections
import numpy as np
import mujoco
import gymnasium as gym
from gymnasium import spaces

import sys
sys.path.insert(0, os.path.dirname(__file__))
from visualize_gaits import (
    CPGController, IDX,
    HIP_SIGN, THIGH_SIGN, CALF_SIGN,
    HIP_AMP, THIGH_AMP, CALF_AMP, FRONT_THIGH_OFFSET,
    FALL_HEIGHT, FALL_PITCH, FALL_ROLL,
    GAITS,
)

# ── Part 2 / 10 : constants ────────────────────────────────────────────────────
MODEL_PATH  = os.path.join(os.path.dirname(__file__), "models", "pug_scene.xml")

# Timing
CTRL_HZ     = 50             # policy decision frequency (Hz)
PHYS_HZ     = 1000           # physics integration frequency (Hz)
SUBSTEPS    = PHYS_HZ // CTRL_HZ   # physics steps per policy step = 20
DT_PHYS     = 1.0 / PHYS_HZ       # 0.001 s
DT_CTRL     = 1.0 / CTRL_HZ       # 0.02 s

# Episode limits
MAX_STEPS   = 750            # 15 s at CTRL_HZ — chosen to exceed the 14-s right-split
                             # settling transient measured in E-nodist experiments.
SPAWN_HEIGHT = 0.016         # m — just enough for feet to settle (verified in sim)

# Action scales  (Phase 1: 8-dim CPG modulation)
LEG_ORDER          = ['lf', 'lb', 'rf', 'rb']   # canonical leg ordering for actions
THIGH_DELTA_SCALE  = 0.25    # rad — allows ±THIGH_AMP range (halve or double swing)
HIP_DELTA_SCALE    = 0.15    # rad — matches AA_MAX from turning experiments

# IMU stabilisation (kept active during training; see README §Pre-Training Open Questions)
K_PITCH = 1.5                # calf-offset gain for pitch correction
K_ROLL  = -0.8               # hip DC-offset gain for roll correction (tuned from -0.4 for stability)

# Observation layout (64-dim)
OBS_RPY_START    = 0
OBS_ANGVEL_START = 3
OBS_LINVEL_START = 6
OBS_JPOS_START   = 9
OBS_JVEL_START   = 21
OBS_ACT_START    = 33        # 9-dim previous action (8 deltas + 1 alpha)
OBS_CMD_START    = 42
OBS_LIDAR_START  = 45
OBS_CPG_START    = 57        # sin/cos of thigh phase × 4 legs = 8 dims
OBS_DIM          = 65

# Reward weights
# W_ROLL = -2.0 is empirically motivated: at 5° sustained roll (the elevated
# regime measured in E-nodist), this produces -0.015/step → -22.5 over 1500 steps,
# a meaningful fraction of the max velocity reward (~2×1500=3000).
W_LIN_VEL     =  1.0
W_FWD_VEL     =  2.5         # Bonus for running faster forward (phase 3: speed push)
W_ANG_VEL     =  0.5
W_ALIVE       =  0.01        # Almost zero alive bonus
W_UPRIGHT     =  2.0         # Exponential bonus for being perfectly upright
W_ROLL        = -3.0         # Linear penalty (absolute value)
W_PITCH       = -3.0         # Linear penalty (absolute value)
W_YAW_DRIFT   = -0.8         # Softened to give headroom for speed vs. heading trade-off
W_LATERAL_DRIFT = -1.5       # Softened to give headroom for speed vs. lateral stability
W_TORQUE      = -2e-4   # L2 on clamped actuator_force — general effort smoothness
W_CALF_TORQUE = -0.18   # L2 on UNSATURATED calf demand kp*(ctrl-qpos); strong penalty
                         # Calibration: median calf demand 0.83 Nm, 4 legs → 2.76 Nm²
                         # cost ~0.5/step vs velocity reward ~0.3/step at 0.12 m/s
W_ACTION_RATE = -0.05
W_ACTION_MAG  = -0.15   # Softer initial L2 penalty on raw action magnitude to prevent limping
W_FOOT_SLIP   = -0.05
W_TERMINATE   = -50.0

# Calf actuator indices (verified: act[2,5,8,11] → lf/lb/rf/rb_calf_act)
# Must match pug_scene.xml actuator order. Confirmed by mj_id2name mapping in
# torque_diagnostic_v2.py — do not change without re-verifying.
CALF_ACT_IDS  = [2, 5, 8, 11]
KP            = 25.0  # pug_scene.xml <position kp="25.0"/> — all 12 actuators

# Velocity command ranges
CMD_VX_RANGE  = (-0.1,  0.40) # Phase 9: Capped at hardware limit (0.4 m/s)
CMD_VY_RANGE  = (-0.1,  0.1)
CMD_YAW_RANGE = (-0.4,  0.4)

# Domain randomisation
DR_FRICTION_RANGE = (0.3, 1.0)   # pug_scene.xml ground/foot geom: 0.8 (static)
                                   # range: dry carpet (0.3) to rubber/concrete (1.0)
                                   # ⚠ Test 15 (tilt surface) not yet run — provisional
DR_MASS_SCALE     = 0.30          # ±30% per link — CAD total 2.038 kg (pug_scene.xml)
                                   # ⚠ Test 14 (physical scale) not yet run — provisional
                                   # Servo mass (12×62g=0.744kg) may be unaccounted in CAD
DR_KP_SCALE       = 0.20          # ±20% kp — informed estimate, no hw test
DR_LATENCY_RANGE  = (17, 31)      # ms  RTT p5–p95 (hw_characterisation.json Test 8, n=300)
                                   # Max spike observed: 111.4 ms (tail outlier, not typical)
                                   # Effective servo read rate: 46.9 Hz (not 100 Hz — RTT limited)

# Sensor layout in data.sensordata
#   [0:3]  accelerometer  [3:6]  gyro  [6:10] quaternion  [10:13] linvel
#   [13:73] LiDAR raw — 12 sectors × 5 sub-rays = 60 floats
#           _process_lidar min-pools these to 12 sector readings before obs.
SENSOR_GYRO_SLICE   = slice(3,  6)
SENSOR_QUAT_SLICE   = slice(6,  10)
SENSOR_LINVEL_SLICE = slice(10, 13)
SENSOR_LIDAR_SLICE  = slice(13, 73)   # 60 raw values: 12 sectors × 5 sub-rays

# LiDAR post-processing (mirrors laser_filter.yaml)
LIDAR_SECTORS    = 12           # angular buckets, one per 30°
LIDAR_SUBRAYS    = 5            # sub-rays per sector (at -12°,-6°,0°,+6°,+12°)
LIDAR_REAR_MASK  = list(range(4, 9))
LIDAR_CLIP_MIN   = 0.2
LIDAR_CLIP_MAX   = 12.0
LIDAR_NOISY_DIST = 3.0
LIDAR_NOISE_MAX  = 0.15


# ── Part 2b / 10 : Hardware Ground Truth (hw_characterisation.json) ────────────
# Source: src/pug_bringup/scripts/hw_characterisation.json (measured July 2026)
# ⚠ PROVISIONAL — all actuator tests were UNLOADED (robot suspended in air).
#   Loaded response will be slower. Tests 6+7 must be rerun on ground before
#   these values are used for physics model tuning.
#
# Communication (Test 8, n=300 polls)
HW_EFFECTIVE_POLL_HZ     = 46.9       # Hz  — true servo observation rate (RTT-limited)
HW_LATENCY_P5_MS         = 17.3       # ms  — DR_LATENCY_RANGE lower bound
HW_LATENCY_P95_MS        = 30.8       # ms  — DR_LATENCY_RANGE upper bound
HW_LATENCY_MAX_SPIKE_MS  = 111.4      # ms  — worst-case outlier; sizes latency buffer
#
# Encoder / Position Quantisation (Test 11)
HW_ENCODER_QUANT_RAD     = 0.004189   # rad per encoder count (0.240°/unit, 1000-unit range)
HW_VEL_NOISE_RAD_S       = 0.197      # rad/s min observable velocity noise at 46.9 Hz
#                                       = HW_ENCODER_QUANT_RAD × HW_EFFECTIVE_POLL_HZ
#
# Actuator Bandwidth — Bode, small-signal, unloaded (Test 6)
HW_BANDWIDTH_3DB_HZ      = 5.5        # Hz  — consistent across hip, thigh, calf
HW_CPG_MAX_TRACKABLE_HZ  = 1.5        # Hz  — above this, phase lag >40° on thigh
#
# Backlash (Test 9, unloaded)
HW_BACKLASH_RAD = {
    'hip':   0.000209,   # rad — at/below encoder resolution; effectively zero
    'thigh': 0.000209,   # rad — at/below encoder resolution; effectively zero
    'calf':  0.001676,   # rad — confirmed real; directional asymmetry observed
}
HW_LINKAGE_BACKLASH_RAD  = 0.001466   # rad — four-bar linkage play (calf only)
#                                       = calf_backlash − thigh_backlash
#
# IMU Static Characterisation (Test 10, n=250 samples, standstill, flat surface)
HW_GYRO_BIAS_RAD_S       = np.array([0.01169, -0.00525, -0.00133]) # rad/s [X, Y, Z]
HW_GYRO_NOISE_STD        = np.array([0.00229,  0.01423,  0.00261]) # rad/s
HW_ACCEL_BIAS_MS2        = np.array([0.046,    0.589,    0.052])   # m/s² [X, Y, Z]
HW_ACCEL_NOISE_STD       = np.array([0.238,    0.033,    0.162])   # m/s²

# Accelerometer-derived orientation noise (hardware: atan2 estimation on moving robot)
# Measured empirically: ~0.05 rad (~3°) std when walking, ~0.02 rad at standstill
HW_RPY_NOISE_STD_WALK    = np.array([0.05, 0.05, 0.0], dtype=np.float32)  # rad, yaw ignored
# ⚠ Y-axis accel bias = +0.589 m/s² — anomalously large.
#   Do NOT zero in software without understanding source (firmware vs. board misalignment).
# ⚠ Y-axis gyro noise = 0.0142 rad/s — 6× higher than X/Z. Investigate root cause.
# ⚠ ROS driver covariance hardcodes 0.0004; measured X accel variance = 0.0566 (141×).
#   Any downstream EKF has incorrect noise assumptions until driver is patched.


# ── Part 3 / 10 : class definition & __init__ ──────────────────────────────────
class PugEnv(gym.Env):
    """
    ROSpug CPG-modulation Gymnasium environment.

    The CPG generates baseline joint positions; the RL policy outputs
    per-leg Δthigh_amp and Δhip_amp that modulate the CPG setpoints
    before computing joint commands.  IMU feedback (k_pitch, k_roll)
    runs inside _cpg_to_joints and is NOT part of the action space.
    """

    metadata = {"render_modes": ["human", "rgb_array"], "render_fps": CTRL_HZ}

    def __init__(
        self,
        render:      bool = False,
        seed:        int  = 0,
        domain_rand: bool = True,
    ):
        """
        Args:
            render      : Open a passive MuJoCo viewer window.
            seed        : RNG seed.
            domain_rand : Enable domain randomisation (disable for eval).
        """
        super().__init__()

        self.render_mode  = "human" if render else None
        self.domain_rand  = domain_rand
        self._viewer      = None
        self._rng         = np.random.default_rng(seed)

        # ── Physics ──────────────────────────────────────────────────────────
        self._model = mujoco.MjModel.from_xml_path(MODEL_PATH)
        self._data  = mujoco.MjData(self._model)
        self._model.opt.timestep = DT_PHYS

        # Cache nominal actuator gains for DR perturbation
        self._nominal_kp = self._model.actuator_gainprm[:, 0].copy()

        # ── CPGs (Option B: Parallel Phase-Aligned CPGs) ──────────────────────
        self._cpg_trot = CPGController(gait_id=1)
        self._cpg_walk = CPGController(gait_id=3)
        self._cpg_trot_native_omega = self._cpg_trot.omega[0]
        self._cpg_walk_native_omega = self._cpg_walk.omega[0]

        # ── Action latency FIFO (serial bus delay simulation) ─────────────────
        # max latency = 25 ms → 25 physics steps
        max_lat_steps = int(DR_LATENCY_RANGE[1] / 1000 * PHYS_HZ) + 1
        self._latency_buf: collections.deque = collections.deque(maxlen=max_lat_steps)
        self._latency_steps = 0

        # ── Foot geom ids (for slip penalty) ─────────────────────────────────
        self._foot_geom_ids = [
            mujoco.mj_name2id(self._model, mujoco.mjtObj.mjOBJ_GEOM, n)
            for n in ["lf_foot", "lb_foot", "rf_foot", "rb_foot"]
        ]

        # ── Episode state ─────────────────────────────────────────────────────
        # NOTE: Software LPF (sw_joint_pos/vel) removed — servo lag is now
        # simulated natively by MuJoCo via timeconst="0.029" on all actuators
        # in pug_scene.xml (mjDYN_FILTEREXACT, tau = 1/(2*pi*5.5 Hz) = 0.029 s).
        self._step_count    = 0
        self._prev_action   = np.zeros(9)    # 9-dim (8 deltas + 1 mixing weight)
        self._cmd_vel       = np.zeros(3)    # (vx, vy, yaw_rate)
        # IMU bias fields — randomised per episode in _apply_domain_rand
        # Initialised to zero; DR injects hardware-measured noise distributions
        self._imu_gyro_bias = np.zeros(3, dtype=np.float32)  # rad/s [X, Y, Z]
        self._imu_accel_bias = np.zeros(2, dtype=np.float32) # m/s² [X, Y] only
        self._imu_rpy_noise_std = np.zeros(3, dtype=np.float32) # rad [Roll, Pitch, Yaw]

        # ── Spaces ────────────────────────────────────────────────────────────
        obs_high = np.full(OBS_DIM, np.inf, dtype=np.float32)
        self.observation_space = spaces.Box(-obs_high, obs_high, dtype=np.float32)

        # Normalised actions ∈ [-1, 1]; scaled internally
        # [0:4] delta thigh, [4:8] delta hip, [8] mixing weight alpha (Trot <-> Walk)
        self.action_space = spaces.Box(
            low=-1.0, high=1.0, shape=(9,), dtype=np.float32
        )

    # ── Part 4 / 10 : reset() ──────────────────────────────────────────────────

    def reset(self, seed=None, options=None):
        if seed is not None:
            self._rng = np.random.default_rng(seed)

        # Reset physics to spawn pose
        mujoco.mj_resetData(self._model, self._data)
        self._data.qpos[2]   = SPAWN_HEIGHT
        self._data.qpos[3:7] = [1.0, 0.0, 0.0, 0.0]

        # Randomise initial joint pose ±5° to avoid pose overfitting
        self._data.qpos[7:] += self._rng.uniform(-0.087, 0.087, size=12)
        mujoco.mj_forward(self._model, self._data)

        # Sample command velocity
        self._cmd_vel = self._sample_command()

        # Apply domain randomisation
        if self.domain_rand:
            self._apply_domain_rand()

        # Fresh CPG and episode state
        self._cpg_trot    = CPGController(gait_id=1)
        self._cpg_walk    = CPGController(gait_id=3)
        self._step_count  = 0
        self._prev_action = np.zeros(9)
        # Note: _imu_gyro_bias and _imu_accel_bias are intentionally NOT reset here.
        # When domain_rand=True, they are set by _apply_domain_rand() above.
        # When domain_rand=False, they remain zero from __init__ / previous reset.

        # Fill latency buffer with neutral (zero-delta) actions
        self._latency_buf.clear()
        for _ in range(self._latency_buf.maxlen):
            self._latency_buf.append(np.zeros(8))  # only 8 deltas are delayed

        # 0.5 s physics warm-up so the robot settles before RL takes over
        for _ in range(int(0.5 * PHYS_HZ)):
            # During warm-up, use Walk gait (alpha=0) to be safe
            self._cpg_walk.omega[:] = self._cpg_walk_native_omega
            theta_walk = self._cpg_walk.step(DT_PHYS)
            self._cpg_trot.step(DT_PHYS) # keep phase aligned
            ctrl = self._cpg_to_joints(theta_walk, gait_id=3)
            self._data.ctrl[:] = ctrl
            mujoco.mj_step(self._model, self._data)

        obs  = self._get_obs()
        info = {}
        return obs.astype(np.float32), info

    # ── Part 5 / 10 : step() ──────────────────────────────────────────────────

    def step(self, action: np.ndarray):
        """
        action : np.ndarray shape (8,), values ∈ [-1, 1]
            [0:4] Δthigh_amp per leg [lf, lb, rf, rb]
            [4:8] Δhip_amp   per leg [lf, lb, rf, rb]
        """
        action = np.clip(action, -1.0, 1.0)

        # Decode into physical deltas
        delta_thigh = action[:4] * THIGH_DELTA_SCALE   # rad
        delta_hip   = action[4:8] * HIP_DELTA_SCALE     # rad
        
        # alpha in [0, 1] for blending. 1.0 = Trot, 0.0 = Walk.
        alpha = (action[8] + 1.0) / 2.0

        # Push decoded deltas into latency FIFO
        self._latency_buf.append(np.concatenate([delta_thigh, delta_hip]))
        delayed = self._latency_buf[0]   # oldest entry = most delayed
        d_thigh_delayed = delayed[:4]
        d_hip_delayed   = delayed[4:8]
        
        # Compute shared phase clock speed
        omega_blend = alpha * self._cpg_trot_native_omega + (1.0 - alpha) * self._cpg_walk_native_omega
        self._cpg_trot.omega[:] = omega_blend
        self._cpg_walk.omega[:] = omega_blend

        terminated = False
        for _ in range(SUBSTEPS):
            # CPG steps at physics rate for smooth oscillator dynamics
            theta_trot = self._cpg_trot.step(DT_PHYS)
            theta_walk = self._cpg_walk.step(DT_PHYS)
            
            ctrl_trot = self._cpg_to_joints(theta_trot, d_thigh_delayed, d_hip_delayed, gait_id=1)
            ctrl_walk = self._cpg_to_joints(theta_walk, d_thigh_delayed, d_hip_delayed, gait_id=3)
            
            # Blend
            ctrl = alpha * ctrl_trot + (1.0 - alpha) * ctrl_walk
            
            self._data.ctrl[:] = ctrl
            mujoco.mj_step(self._model, self._data)
            if self._is_terminated():
                terminated = True
                break

        self._step_count += 1
        truncated = self._step_count >= MAX_STEPS

        obs    = self._get_obs()
        reward = self._compute_reward(action, terminated)
        self._prev_action = action.copy()

        info = {
            "step":    self._step_count,
            "cmd_vel": self._cmd_vel.copy(),
            "base_z":  self._data.qpos[2],
        }

        if self.render_mode == "human":
            self._render_frame()

        return obs.astype(np.float32), float(reward), terminated, truncated, info

    def close(self):
        if self._viewer is not None:
            self._viewer.close()
            self._viewer = None

    # ── Part 6 / 10 : _cpg_to_joints() — CPG → joint targets with IMU ─────────

    def _get_roll_pitch(self):
        """Extract roll and pitch in radians from the quaternion in qpos."""
        qw, qx, qy, qz = self._data.qpos[3:7]
        roll  = math.atan2(2*(qw*qx + qy*qz), 1 - 2*(qx*qx + qy*qy))
        pitch = math.asin(max(-1.0, min(1.0, 2*(qw*qy - qz*qx))))
        return roll, pitch

    def _cpg_to_joints(
        self,
        theta:       np.ndarray,
        delta_thigh: np.ndarray | None = None,
        delta_hip:   np.ndarray | None = None,
        gait_id:     int = 1,
    ) -> np.ndarray:
        """
        Map CPG oscillator state → 12 joint position targets.

        Applies:
          1. Per-leg amplitude modulation via delta_thigh / delta_hip
          2. IMU pitch correction via K_PITCH (calf stance offset)
          3. IMU roll  correction via K_ROLL  (hip DC bias)

        IMU channels are NOT in the action space — they act as a background
        stabiliser. delta_thigh and delta_hip are from the RL policy.
        (See README §IMU Closed-Loop Stabilisation for mechanism details.)
        """
        if delta_thigh is None:
            delta_thigh = np.zeros(4)
        if delta_hip is None:
            delta_hip = np.zeros(4)

        roll, pitch = self._get_roll_pitch()
        ctrl = np.zeros(12)

        for i, leg in enumerate(LEG_ORDER):
            i_hip, i_thigh, i_calf = IDX[leg]
            hs = HIP_SIGN[leg]
            ts = THIGH_SIGN[leg]
            cs = CALF_SIGN[leg]

            curr_thigh_amp = THIGH_AMP + delta_thigh[i]   # RL modulates amplitude
            curr_hip_amp   = delta_hip[i]                  # HIP_AMP=0; RL provides it

            # Base offsets computed dynamically from forward velocity.
            # Duty factor (β = stance fraction) decays with speed, following the
            # inverse relationship observed in biological quadrupeds (Robilliard 2007).
            # Equations are HEURISTIC approximations — NOT exact regression coefficients.
            # Gait-specific: Trot is a running gait (β ≤ 0.5); Walk is static (β > 0.5).
            # Both formulas are bounded to prevent physically impossible values.
            #   CMD_VX_RANGE = (−0.1, 0.40) m/s, so both formulas span their full range.
            v = abs(self._cmd_vel[0])
            if gait_id == 1:  # Trot — running gait, lower duty factor
                # β at v=0 → 0.50; β at v=0.40 → 0.40 (hits lower bound exactly)
                dynamic_duty_factor = max(0.40, min(0.50, 0.50 - 0.25 * v))
            else:             # Walk (gait_id=3) — static gait, higher duty factor
                # β at v=0 → 0.75; β at v=0.40 → 0.60 (hits lower bound exactly)
                dynamic_duty_factor = max(0.60, min(0.75, 0.75 - 0.375 * v))
            base_calf_offset = CALF_AMP * math.sin(math.pi * (dynamic_duty_factor - 0.5))

            # ── IMU pitch: front legs extend, rear legs retract when nose-down ─
            if leg in ('lf', 'rf'):
                calf_offset = base_calf_offset + K_PITCH * pitch
            else:
                calf_offset = base_calf_offset - K_PITCH * pitch

            # ── IMU roll: DC hip bias widens base of support on falling side ───
            # K_ROLL < 0, so positive roll → left hip_base negative, right positive.
            # This is a DC offset on top of the zero-mean oscillating curr_hip_amp.
            if leg in ('lf', 'lb'):
                hip_base = -K_ROLL * roll
            else:
                hip_base =  K_ROLL * roll

            ctrl[i_hip]   = hs * (curr_hip_amp * theta[i_hip]) + hip_base
            thigh_offset  = FRONT_THIGH_OFFSET if leg in ('lf', 'rf') else 0.0
            ctrl[i_thigh] = ts * (curr_thigh_amp * theta[i_thigh] + thigh_offset)
            ctrl[i_calf]  = cs * max(0.0, CALF_AMP * theta[i_calf] - calf_offset)

        return ctrl


    # ── Part 7 / 10 : _get_obs() ──────────────────────────────────────────────

    def _get_obs(self) -> np.ndarray:
        obs = np.zeros(OBS_DIM, dtype=np.float64)
        d   = self._data

        # ── Attitude (from qpos quaternion, not sensordata, for consistency) ──
        roll, pitch = self._get_roll_pitch()
        qw, qx, qy, qz = d.qpos[3:7]
        yaw = math.atan2(2*(qw*qz + qx*qy), 1 - 2*(qy*qy + qz*qz))

        # ── IMU sensors (with hardware-measured noise injection from DR) ────────
        # _imu_gyro_bias and _imu_accel_bias are zero when domain_rand=False
        obs[OBS_ANGVEL_START:OBS_LINVEL_START] = (
            d.sensordata[SENSOR_GYRO_SLICE] + self._imu_gyro_bias
        )
        obs[OBS_LINVEL_START:OBS_JPOS_START  ] = d.sensordata[SENSOR_LINVEL_SLICE]

        # ── IMU roll/pitch (with orientation noise if DR enabled) ───────────────
        roll_noisy  = roll  + self._rng.normal(0, self._imu_rpy_noise_std[0])
        pitch_noisy = pitch + self._rng.normal(0, self._imu_rpy_noise_std[1])
        
        obs[OBS_RPY_START   :OBS_ANGVEL_START] = [roll_noisy, pitch_noisy, yaw]

        # ── Proprioception ─────────────────────────────────────────────────────
        obs[OBS_JPOS_START:OBS_JVEL_START] = d.qpos[7:19]
        obs[OBS_JVEL_START:OBS_ACT_START ] = d.qvel[6:18]

        # ── Previous action (8-dim) ────────────────────────────────────────────
        obs[OBS_ACT_START:OBS_CMD_START] = self._prev_action

        # ── Velocity command ──────────────────────────────────────────────────
        obs[OBS_CMD_START:OBS_LIDAR_START] = self._cmd_vel

        # ── LiDAR (filtered, 12 rays) ─────────────────────────────────────────
        lidar = d.sensordata[SENSOR_LIDAR_SLICE].copy()
        obs[OBS_LIDAR_START:OBS_CPG_START] = self._process_lidar(lidar)

        # ── CPG phase: sin/cos of thigh oscillator y-state per leg ───────────
        # Allows the policy to synchronise Δthigh/Δhip with gait phase.
        # CPG state y (index 1 of each oscillator pair) encodes the phase;
        # at unit amplitude r≈1, y = sin(φ) and x = cos(φ).
        cpg_phase = []
        for leg in LEG_ORDER:
            _, i_thigh, _ = IDX[leg]
            # Access CPG state: self._cpg_trot.y holds the y-state array (12-dim)
            y_state = self._cpg_trot.y[i_thigh]
            x_state = self._cpg_trot.x[i_thigh]
            cpg_phase.extend([math.sin(math.atan2(y_state, x_state)),
                               math.cos(math.atan2(y_state, x_state))])
        obs[OBS_CPG_START:] = cpg_phase

        return obs

    def _process_lidar(self, raw: np.ndarray) -> np.ndarray:
        """
        Convert raw sensordata (60-dim, 12 sectors × 5 sub-rays) to a
        12-dim filtered range vector matching the hardware min-pooling.

        Pipeline:
          1. Replace MuJoCo miss sentinel (< 0) with LIDAR_CLIP_MAX per sub-ray
          2. Min-pool 5 sub-rays → 1 reading per sector  (matches MS200 beam bundle)
          3. Mask rear sectors  → LIDAR_CLIP_MAX
          4. Add distance-dependent Gaussian noise to close readings
          5. Clip to [LIDAR_CLIP_MIN, LIDAR_CLIP_MAX]

        Training on min-pooled sim rays means the policy sees thin obstacles with
        the same detection probability as it will on hardware (any sub-ray hit
        suffices), eliminating the single-ray vs. beam-bundle domain gap.
        """
        r = raw.copy()
        # Step 1: replace MuJoCo miss sentinel before taking the minimum
        r[r < 0] = LIDAR_CLIP_MAX

        # Step 2: min-pool → shape (LIDAR_SECTORS,)
        sectors = r.reshape(LIDAR_SECTORS, LIDAR_SUBRAYS)
        out = sectors.min(axis=1)

        # Steps 3–5: per-sector filtering
        for i in range(LIDAR_SECTORS):
            if i in LIDAR_REAR_MASK:
                out[i] = LIDAR_CLIP_MAX
                continue
            if out[i] < LIDAR_NOISY_DIST:
                std = LIDAR_NOISE_MAX * max(0.0, 1.0 - out[i] / LIDAR_NOISY_DIST)
                out[i] += self._rng.normal(0.0, std)
            if out[i] < LIDAR_CLIP_MIN or out[i] > LIDAR_CLIP_MAX:
                out[i] = LIDAR_CLIP_MAX
        return out

    # ── Part 8 / 10 : _compute_reward() ───────────────────────────────────────

    def _compute_reward(self, action: np.ndarray, terminated: bool) -> float:
        """
        Composite reward. Key design choices from pre-training experiments:

        W_ROLL = -2.0  (separate from pitch):
            At 5° sustained roll (the elevated regime from E-nodist right-split),
            this produces -0.015/step → -22.5 over a 1500-step episode —
            a meaningful fraction of max velocity reward (≈3000) so the policy
            has gradient to avoid provoking the right-split transient.

        See pug_rl/README.md §Pre-Training Open Questions §2 for the full
        check: does the reward distinguish right-split from left-split episodes?
        """
        d   = self._data
        cmd = self._cmd_vel

        # ── Velocity tracking & Forward Bonus ─────────────────────────────────
        vxy     = d.sensordata[SENSOR_LINVEL_SLICE][:2]
        lin_err = float(np.linalg.norm(cmd[:2] - vxy) ** 2)
        r_lin   = math.exp(-lin_err / 0.15)  # sharper kernel → steeper gradient near target

        # Velocity bonus: reward forward progress only (no negative signal for backward steps)
        r_fwd   = max(0.0, float(vxy[0]))

        gyro     = d.sensordata[SENSOR_GYRO_SLICE]
        ang_err  = float((cmd[2] - gyro[2]) ** 2)
        r_ang    = math.exp(-ang_err / 0.25)

        # ── Alive ─────────────────────────────────────────────────────────────
        r_alive = 0.0 if terminated else 1.0

        # ── Orientation (Upright bonus + roll/pitch penalty) ──────────────────
        roll, pitch = self._get_roll_pitch()
        
        # Upright bonus: peaks at 1.0 when perfectly level, drops very sharply as it tilts
        r_upright = math.exp(-(roll**2 + pitch**2) / 0.01)
        
        r_roll  = abs(roll)
        r_pitch = abs(pitch)

        # ── Yaw drift penalty (heading error from initial facing direction) ─────
        # Extract current yaw from quaternion
        q = d.qpos[3:7]  # [w, x, y, z]
        yaw = math.atan2(2*(q[0]*q[3] + q[1]*q[2]),
                         1 - 2*(q[2]**2 + q[3]**2))
        r_yaw_drift = abs(yaw)
        
        # ── Lateral drift penalty ─────────────────────────────────────────────
        r_lat = abs(vxy[1])

        # ── Torque (L2, clamped forces — general effort smoothness) ────────────
        r_torque = float(np.sum(d.actuator_force ** 2))

        # ── Calf torque: UNSATURATED demand kp*(ctrl - qpos) ─────────────────
        # Computed in parallel without feeding back into physics — the policy
        # sees its true demand, not the clipped shadow, giving a real gradient.
        # Formula: MuJoCo <position kp=25.0> with no kv/biasprm; joint damping
        # (0.8) is a separate passive term and does NOT enter the actuator force.
        r_calf_torque = 0.0
        for act_id in CALF_ACT_IDS:
            jid       = self._model.actuator_trnid[act_id, 0]
            qpos_addr = self._model.jnt_qposadr[jid]
            unsat     = KP * (d.ctrl[act_id] - d.qpos[qpos_addr])
            r_calf_torque += unsat * unsat

        # ── Action rate (smoothness) ──────────────────────────────────────────
        r_act_rate = float(np.sum((action - self._prev_action) ** 2))

        # ── Action magnitude (symmetry/limp prevention) ───────────────────────
        r_act_mag = float(np.sum(action ** 2))

        # ── Foot slip: contact × horizontal foot velocity ─────────────────────
        r_slip = 0.0
        for gid in self._foot_geom_ids:
            in_contact = any(
                (c.geom1 == gid or c.geom2 == gid)
                for c in d.contact[:d.ncon]
            )
            if in_contact:
                body_id  = self._model.geom_bodyid[gid]
                foot_vel = np.zeros(6)
                mujoco.mj_objectVelocity(
                    self._model, d, mujoco.mjtObj.mjOBJ_BODY,
                    body_id, foot_vel, 0
                )
                r_slip += float(np.sum(foot_vel[3:5] ** 2))

        # ── Termination ───────────────────────────────────────────────────────
        r_term = 1.0 if terminated else 0.0

        reward = (
            W_LIN_VEL     * r_lin        +
            W_FWD_VEL     * r_fwd        +
            W_ANG_VEL     * r_ang        +
            W_ALIVE       * r_alive      +
            W_UPRIGHT     * r_upright    +
            W_ROLL        * r_roll       +
            W_PITCH       * r_pitch      +
            W_YAW_DRIFT   * r_yaw_drift  +
            W_LATERAL_DRIFT * r_lat      +
            W_TORQUE      * r_torque     +
            W_CALF_TORQUE * r_calf_torque +
            W_ACTION_RATE * r_act_rate   +
            W_ACTION_MAG  * r_act_mag    +
            W_FOOT_SLIP   * r_slip       +
            W_TERMINATE   * r_term
        )

        return max(0.0, reward)

    # ── Part 9 / 10 : termination, domain-rand, command sampling ──────────────

    def _is_terminated(self) -> bool:
        """
        Fall conditions (mirrors visualize_gaits.py needs_reset, plus roll tightened
        from 25° to 20° to catch sustained lean before full collapse).
        """
        base_z = self._data.qpos[2]
        roll, pitch = self._get_roll_pitch()
        return (
            base_z < FALL_HEIGHT   or
            abs(roll)  > FALL_ROLL  or
            abs(pitch) > FALL_PITCH
        )

    def _apply_domain_rand(self):
        """Per-episode randomisation of physics parameters."""
        # Ground friction — pug_scene.xml default=0.8; range spans surface types
        self._model.geom_friction[0, 0] = self._rng.uniform(*DR_FRICTION_RANGE)

        # Link mass ±30% — CAD total 2.038 kg (pug_scene.xml); provisional until Test 14
        for i in range(self._model.nbody):
            scale = 1.0 + self._rng.uniform(-DR_MASS_SCALE, DR_MASS_SCALE)
            self._model.body_mass[i] = max(1e-4, self._model.body_mass[i] * scale)

        # Center of Mass perturbation on the base torso (body 1) to simulate asymmetry
        # We shift X and Y by ±0.03m (~3cm) to force the policy to balance dynamically
        if self._model.nbody > 1:
            self._model.body_ipos[1, 0] += self._rng.uniform(-0.015, 0.015)
            self._model.body_ipos[1, 1] += self._rng.uniform(-0.015, 0.015)

        # Actuator Kp ±20%
        for i in range(self._model.nu):
            scale = 1.0 + self._rng.uniform(-DR_KP_SCALE, DR_KP_SCALE)
            self._model.actuator_gainprm[i, 0] = self._nominal_kp[i] * scale

        # Serial bus latency — empirical RTT p5–p95 = 17–31 ms (hw_characterisation.json Test 8)
        # Max spike 111.4 ms sizes the latency buffer; p5–p95 is the typical training range
        lat_ms = self._rng.integers(
            int(DR_LATENCY_RANGE[0]),
            int(DR_LATENCY_RANGE[1]) + 1
        )
        self._latency_steps = int(lat_ms / 1000 * PHYS_HZ)

        # ── IMU observation noise (Test 10, n=250, standstill) ──────────────────
        # Per-episode bias sampled from measured hardware distributions.
        # Teaches the policy to be robust to the IMU drift experienced on real
        # hardware during a 15s deployment episode.
        #
        # Gyro: sample from measured bias distribution [X, Y, Z]
        self._imu_gyro_bias = self._rng.normal(
            loc   = HW_GYRO_BIAS_RAD_S,
            scale = HW_GYRO_NOISE_STD,
        ).astype(np.float32)
        #
        # Accel [X, Y only — Z is gravity and is correct in sim]:
        # Y-axis 0.589 m/s² bias is anomalous; clip to ±1.5 m/s² to prevent
        # extreme outliers that would be OOD for the policy
        self._imu_accel_bias = np.clip(
            self._rng.normal(
                loc   = HW_ACCEL_BIAS_MS2[:2],
                scale = HW_ACCEL_NOISE_STD[:2],
            ),
            -1.5, 1.5
        ).astype(np.float32)
        
        # ── Orientation noise (accelerometer-derived RPY — hardware has no gyro fusion) ─
        # Randomly scale noise std between 0 (perfect IMU) and 1.5× worst-case
        scale = self._rng.uniform(0.0, 1.5)
        self._imu_rpy_noise_std = HW_RPY_NOISE_STD_WALK * scale

    def _sample_command(self) -> np.ndarray:
        """Sample a random target velocity within physical limits.

        Reverted to pure uniform sampling for LSTM phase, since CMD_VX_RANGE
        is now capped at the hardware-achievable 0.40 m/s.
        """
        return np.array([
            self._rng.uniform(*CMD_VX_RANGE),
            self._rng.uniform(*CMD_VY_RANGE),
            self._rng.uniform(*CMD_YAW_RANGE),
        ])

    # ── Part 10 / 10 : rendering, properties, sanity-check entry point ─────────

    def _render_frame(self):
        if self._viewer is None:
            self._viewer = mujoco.viewer.launch_passive(self._model, self._data)
        self._viewer.sync()

    def render(self):
        if self.render_mode == "human":
            self._render_frame()

    # Expose read-only handles for external evaluation scripts
    @property
    def model(self):  return self._model
    @property
    def data(self):   return self._data
    @property
    def cpg(self):    return self._cpg
    @property
    def cmd_vel(self): return self._cmd_vel.copy()


# ─────────────────────────────────────────────────────────────────────────────
# Sanity check
# ─────────────────────────────────────────────────────────────────────────────
if __name__ == "__main__":
    print("ROSpug PugEnv — sanity check")
    print("=" * 52)

    env = PugEnv(render=False, seed=42, domain_rand=True)
    obs, info = env.reset(seed=42)

    print(f"  Obs space  : {env.observation_space.shape}   dtype={env.observation_space.dtype}")
    print(f"  Act space  : {env.action_space.shape}        dtype={env.action_space.dtype}")
    print(f"  Obs[0:8]   : {obs[:8].round(3)}")
    print(f"  CPG phase  : {obs[56:64].round(3)}")
    print()

    total_r   = 0.0
    n_resets  = 0
    for step in range(300):
        act = env.action_space.sample()
        obs, rew, terminated, truncated, info = env.step(act)
        total_r += rew
        if terminated or truncated:
            n_resets += 1
            print(f"  Episode ended  step={info['step']:4d}  "
                  f"z={info['base_z']:.4f}m  "
                  f"cumR={total_r:.2f}")
            obs, info = env.reset()
            total_r = 0.0

    print(f"\n  {n_resets} episode(s) completed in 300 steps.")
    print(f"  Final obs[0:8]: {obs[:8].round(3)}")
    print("  Sanity check PASSED.")
    env.close()

# v11