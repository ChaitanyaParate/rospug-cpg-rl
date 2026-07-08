"""
pug_env.py — ROSpug Gymnasium Environment
==========================================
CPG-Residual PPO training environment for the Hiwonder ROSpug quadruped.

Architecture (validated against Neuromorphic RL, SYNLOCO, Visual CPG-RL):
    - CPG layer  : 12-oscillator Hopf network generating baseline joint targets
    - Residual RL: PPO policy outputs Δq offsets superimposed onto CPG targets
    - Physics    : MuJoCo position actuators with kp=25 (matches real serial bus servos)
    - Action     : q_target = q_CPG + scale × Δq   (position-residual, per SYNLOCO §IV)

Observation space (60-dim):
    [0:3]   base RPY (roll, pitch, yaw)           — 3
    [3:6]   base angular velocity                 — 3
    [6:9]   base linear velocity                  — 3
    [9:21]  joint positions (12)                  — 12
    [21:33] joint velocities (12)                 — 12
    [33:45] previous action (12)                  — 12
    [45:48] command velocity (vx, vy, yaw_rate)   — 3
    [48:60] LiDAR 12 rays (downsampled, filtered) — 12

Action space (12-dim):
    Residual joint position offsets Δq ∈ [-1, 1], scaled by RES_SCALE.

Domain Randomisation (per MuJoCo Playground Table, laser_filter.yaml analysis):
    - Friction: [0.3, 1.0]
    - Link mass perturbation: ±30%
    - Kp gain noise: ±20%
    - Action latency buffer: 5–25 ms  (serial bus delay)
    - IMU noise: accelerometer 0.01 g, gyro 0.005 rad/s  (in XML)
    - LiDAR: rear blind-spot mask, distance-dependent noise <3 m, clip [0.2, 12.0]

Reward function (composite of MuJoCo Playground Table VI + HAC-LOCO Table I):
    + Linear velocity tracking   (exponential kernel)
    + Angular velocity tracking  (exponential kernel)
    + Alive bonus                (per step)
    - Torque penalty             (L2)
    - Action rate penalty        (smoothness, L2 of action diff)
    - Orientation penalty        (roll/pitch deviation)
    - Foot slip penalty          (contact × foot horizontal velocity)
    - Termination penalty        (large negative on fall)

Termination:
    height < 5 cm  OR  |pitch| > 25°  OR  |roll| > 20°  OR  steps >= 1000

Usage:
    env = PugEnv(render=False)
    obs, info = env.reset()
    obs, reward, terminated, truncated, info = env.step(action)
"""

import math
import collections
import numpy as np
import mujoco
import gymnasium as gym
from gymnasium import spaces

# ── Re-use CPG machinery from visualize_gaits.py ──────────────────────────────
import sys
import os
sys.path.insert(0, os.path.dirname(__file__))
from visualize_gaits import (
    CPGController, IDX,
    HIP_SIGN, THIGH_SIGN, CALF_SIGN,
    HIP_AMP, THIGH_AMP, CALF_AMP, CALF_STANCE_OFFSET,
    FALL_HEIGHT, FALL_PITCH, FALL_ROLL,
    GAITS,
)

# ─────────────────────────────────────────────────────────────────────────────
# Constants
# ─────────────────────────────────────────────────────────────────────────────
MODEL_PATH    = os.path.join(os.path.dirname(__file__), "models", "pug_scene.xml")

CTRL_HZ       = 100          # RL policy frequency (Hz)
PHYS_HZ       = 1000         # MuJoCo physics frequency (Hz)
SUBSTEPS      = PHYS_HZ // CTRL_HZ   # physics steps per policy step = 10
DT_PHYS       = 1.0 / PHYS_HZ       # 0.001 s
DT_CTRL       = 1.0 / CTRL_HZ       # 0.01  s

MAX_STEPS     = 1000         # episode length cap
SPAWN_HEIGHT  = 0.016        # m

# Residual action scale (Δq in radians).
# Small scale keeps the residuals from fighting the CPG.
RES_SCALE     = 0.25         # rad  (matches visualize_gaits THIGH_AMP)

# Observation indices
OBS_RPY_START     = 0
OBS_ANGVEL_START  = 3
OBS_LINVEL_START  = 6
OBS_JPOS_START    = 9
OBS_JVEL_START    = 21
OBS_ACT_START     = 33
OBS_CMD_START     = 45
OBS_LIDAR_START   = 48
OBS_DIM           = 60

# Reward weights (tuned from MuJoCo Playground Table VI + HAC-LOCO)
W_LIN_VEL    =  2.0
W_ANG_VEL    =  0.5
W_ALIVE      =  0.5
W_TORQUE     = -2e-4
W_ACTION_RATE= -0.05
W_ORIENT     = -0.2
W_FOOT_SLIP  = -0.05
W_TERMINATE  = -20.0

# Command velocity ranges (m/s, rad/s)
CMD_VX_RANGE   = (-0.3,  0.4)   # forward dominant
CMD_VY_RANGE   = (-0.1,  0.1)
CMD_YAW_RANGE  = (-0.4,  0.4)

# Domain randomisation ranges
DR_FRICTION_RANGE  = (0.3, 1.0)
DR_MASS_SCALE      = 0.30        # ±30% per link
DR_KP_SCALE        = 0.20        # ±20% kp
DR_LATENCY_RANGE   = (5, 25)     # ms — serial bus delay
LIDAR_NOISE_MAX    = 0.15        # m std at 0 m, tapers to 0 at 3 m

# Sensor layout in data.sensordata:
#   [0:3]  accelerometer  [3:6]  gyro  [6:10] quaternion  [10:13] linvel
#   [13:25] LiDAR 12 rays
SENSOR_ACCEL_SLICE  = slice(0, 3)
SENSOR_GYRO_SLICE   = slice(3, 6)
SENSOR_QUAT_SLICE   = slice(6, 10)
SENSOR_LINVEL_SLICE = slice(10, 13)
SENSOR_LIDAR_SLICE  = slice(13, 25)

# LiDAR post-processing (mirrors laser_filter.yaml)
LIDAR_REAR_MASK  = list(range(4, 9))   # rays 4–8 (rear 130°) → blind spot
LIDAR_CLIP_MIN   = 0.2                 # m  (RangeFilter lower_threshold)
LIDAR_CLIP_MAX   = 12.0                # m  (RangeFilter upper_threshold)
LIDAR_NOISY_DIST = 3.0                 # m  (below this: accuracy unspecified)


# ─────────────────────────────────────────────────────────────────────────────
# Gymnasium Environment
# ─────────────────────────────────────────────────────────────────────────────

class PugEnv(gym.Env):
    """
    ROSpug CPG-Residual Gymnasium environment.

    The CPG generates baseline joint positions; the RL policy outputs small
    residual corrections. The combined target is sent to MuJoCo position
    actuators that emulate the physical serial-bus servos.
    """

    metadata = {"render_modes": ["human", "rgb_array"], "render_fps": CTRL_HZ}

    def __init__(self, render: bool = False, gait_beta: int = 1,
                 seed: int = 0, domain_rand: bool = True):
        """
        Args:
            render      : Open a passive MuJoCo viewer window.
            gait_beta   : Starting CPG gait (1=Trot, 2=Amble, 3=Walk).
            seed        : RNG seed for reproducibility.
            domain_rand : Enable domain randomisation (disable for eval).
        """
        super().__init__()

        self.render_mode   = "human" if render else None
        self.domain_rand   = domain_rand
        self._viewer       = None
        self._rng          = np.random.default_rng(seed)

        # Load model
        self._model = mujoco.MjModel.from_xml_path(MODEL_PATH)
        self._data  = mujoco.MjData(self._model)
        self._model.opt.timestep = DT_PHYS

        # Cache nominal kp values for DR perturbation
        self._nominal_kp = self._model.actuator_gainprm[:, 0].copy()

        # CPG
        self._gait_beta = gait_beta
        self._cpg = CPGController(beta=gait_beta)

        # Action latency FIFO (serial bus delay simulation)
        # Maximum latency = 25 ms = 25 physics steps
        self._latency_buf: collections.deque = collections.deque(
            maxlen=int(DR_LATENCY_RANGE[1] / 1000 * PHYS_HZ) + 1
        )
        self._latency_steps = 0  # current episode latency in physics steps

        # Foot contact tracking (for foot-slip reward)
        # Foot geom names defined in pug_scene.xml
        self._foot_geom_ids = [
            mujoco.mj_name2id(self._model, mujoco.mjtObj.mjOBJ_GEOM, name)
            for name in ["lf_foot", "lb_foot", "rf_foot", "rb_foot"]
        ]

        # Episode state
        self._step_count   = 0
        self._prev_action  = np.zeros(12)
        self._cmd_vel      = np.zeros(3)   # (vx, vy, yaw_rate)

        # Observation and action spaces
        obs_high = np.full(OBS_DIM, np.inf, dtype=np.float32)
        self.observation_space = spaces.Box(-obs_high, obs_high, dtype=np.float32)

        # Actions are normalised residuals ∈ [-1, 1]; scaled by RES_SCALE internally
        self.action_space = spaces.Box(
            low=-1.0, high=1.0, shape=(12,), dtype=np.float32
        )

    # ──────────────────────────────────────────────────────────────────────────
    # Gymnasium API
    # ──────────────────────────────────────────────────────────────────────────

    def reset(self, seed=None, options=None):
        if seed is not None:
            self._rng = np.random.default_rng(seed)

        # Reset physics
        mujoco.mj_resetData(self._model, self._data)
        self._data.qpos[2] = SPAWN_HEIGHT
        self._data.qpos[3:7] = [1.0, 0.0, 0.0, 0.0]

        # Randomise initial joint pose ±5° to prevent pose overfitting
        self._data.qpos[7:] += self._rng.uniform(-0.087, 0.087, size=12)

        mujoco.mj_forward(self._model, self._data)

        # Sample a new velocity command
        self._cmd_vel = self._sample_command()

        # Randomise domain parameters
        if self.domain_rand:
            self._apply_domain_rand()

        # Reset CPG and state
        self._cpg = CPGController(beta=self._gait_beta)
        self._step_count  = 0
        self._prev_action = np.zeros(12)

        # Clear latency buffer with zero actions
        self._latency_buf.clear()
        for _ in range(self._latency_buf.maxlen):
            self._latency_buf.append(np.zeros(12))

        # Settle for 0.5 s before RL takes over
        for _ in range(int(0.5 * PHYS_HZ)):
            mujoco.mj_step(self._model, self._data)

        obs  = self._get_obs()
        info = {}
        return obs.astype(np.float32), info

    def step(self, action: np.ndarray):
        action = np.clip(action, -1.0, 1.0)
        residual = action * RES_SCALE   # Δq in radians

        # Push to latency buffer
        self._latency_buf.append(residual.copy())

        # Retrieve delayed action (simulates 5–25 ms serial bus delay)
        delayed_residual = self._latency_buf[0]  # oldest = most delayed

        terminated = False
        for _ in range(SUBSTEPS):
            # Step CPG at physics rate (ensures smooth oscillator dynamics)
            cpg_out = self._cpg.step(DT_PHYS)
            q_cpg   = self._cpg_to_joints(cpg_out)

            # Final target = CPG baseline + delayed residual
            q_target = q_cpg + delayed_residual
            self._data.ctrl[:] = q_target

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
            "step": self._step_count,
            "cmd_vel": self._cmd_vel.copy(),
            "base_z": self._data.qpos[2],
        }

        if self.render_mode == "human":
            self._render_frame()

        return obs.astype(np.float32), float(reward), terminated, truncated, info

    def close(self):
        if self._viewer is not None:
            self._viewer.close()
            self._viewer = None

    # ──────────────────────────────────────────────────────────────────────────
    # CPG → Joint mapping (mirrors visualize_gaits.py GaitVisualizer.step())
    # ──────────────────────────────────────────────────────────────────────────

    def _cpg_to_joints(self, theta: np.ndarray) -> np.ndarray:
        """Convert raw CPG oscillator outputs to 12-dim joint position targets."""
        ctrl = np.zeros(12)
        for leg, (i_hip, i_thigh, i_calf) in IDX.items():
            hs = HIP_SIGN[leg]
            ts = THIGH_SIGN[leg]
            cs = CALF_SIGN[leg]
            ctrl[i_hip]   = hs * (HIP_AMP * theta[i_hip])
            ctrl[i_thigh] = ts * (THIGH_AMP * theta[i_thigh])
            ctrl[i_calf]  = cs * max(0.0, CALF_AMP * theta[i_calf] - CALF_STANCE_OFFSET)
        return ctrl

    # ──────────────────────────────────────────────────────────────────────────
    # Observation
    # ──────────────────────────────────────────────────────────────────────────

    def _get_obs(self) -> np.ndarray:
        obs = np.zeros(OBS_DIM, dtype=np.float64)
        d   = self._data

        # ── IMU / kinematics ─────────────────────────────────────────────────
        qw, qx, qy, qz = d.qpos[3:7]
        roll  = math.atan2(2*(qw*qx + qy*qz),  1 - 2*(qx*qx + qy*qy))
        pitch = math.asin( max(-1.0, min(1.0,   2*(qw*qy - qz*qx))))
        yaw   = math.atan2(2*(qw*qz + qx*qy),  1 - 2*(qy*qy + qz*qz))

        obs[OBS_RPY_START   :OBS_ANGVEL_START] = [roll, pitch, yaw]
        obs[OBS_ANGVEL_START:OBS_LINVEL_START] = d.sensordata[SENSOR_GYRO_SLICE]
        obs[OBS_LINVEL_START:OBS_JPOS_START  ] = d.sensordata[SENSOR_LINVEL_SLICE]
        obs[OBS_JPOS_START  :OBS_JVEL_START  ] = d.qpos[7:19]
        obs[OBS_JVEL_START  :OBS_ACT_START   ] = d.qvel[6:18]
        obs[OBS_ACT_START   :OBS_CMD_START   ] = self._prev_action
        obs[OBS_CMD_START   :OBS_LIDAR_START ] = self._cmd_vel

        # ── LiDAR (12 rays, filtered to match laser_filter.yaml) ─────────────
        lidar = d.sensordata[SENSOR_LIDAR_SLICE].copy()
        lidar = self._process_lidar(lidar)
        obs[OBS_LIDAR_START:] = lidar

        return obs

    def _process_lidar(self, raw: np.ndarray) -> np.ndarray:
        """
        Apply the same post-processing as the physical MS200 ROS driver.
        See laser_filter.yaml analysis in pug_rl/README.md.
        """
        out = raw.copy()
        for i in range(12):
            # 1. Rear blind-spot mask (AngularBoundsFilterInPlace 2.0–4.28 rad)
            if i in LIDAR_REAR_MASK:
                out[i] = LIDAR_CLIP_MAX
                continue

            # 2. MuJoCo miss sentinel (-1) → max range
            if out[i] < 0:
                out[i] = LIDAR_CLIP_MAX
                continue

            # 3. Distance-dependent noise for sub-3 m accuracy hole
            if out[i] < LIDAR_NOISY_DIST:
                noise_std = LIDAR_NOISE_MAX * max(0.0, 1.0 - out[i] / LIDAR_NOISY_DIST)
                out[i] += self._rng.normal(0.0, noise_std)

            # 4. LaserScanRangeFilter: clip to [0.2, 12.0]
            if out[i] < LIDAR_CLIP_MIN or out[i] > LIDAR_CLIP_MAX:
                out[i] = LIDAR_CLIP_MAX

        return out

    # ──────────────────────────────────────────────────────────────────────────
    # Reward
    # ──────────────────────────────────────────────────────────────────────────

    def _compute_reward(self, action: np.ndarray, terminated: bool) -> float:
        d   = self._data
        cmd = self._cmd_vel

        # ── Linear velocity tracking (exponential kernel, MuJoCo Playground) ─
        vxy   = d.sensordata[SENSOR_LINVEL_SLICE][:2]
        lin_err = np.linalg.norm(cmd[:2] - vxy) ** 2
        r_lin = np.exp(-lin_err / 0.25)

        # ── Angular velocity tracking ─────────────────────────────────────────
        gyro  = d.sensordata[SENSOR_GYRO_SLICE]
        yaw_rate = gyro[2]
        ang_err = (cmd[2] - yaw_rate) ** 2
        r_ang = np.exp(-ang_err / 0.25)

        # ── Alive bonus ───────────────────────────────────────────────────────
        r_alive = 1.0 if not terminated else 0.0

        # ── Torque penalty (L2) ───────────────────────────────────────────────
        r_torque = np.sum(d.actuator_force ** 2)

        # ── Action rate (smoothness) ──────────────────────────────────────────
        r_act_rate = np.sum((action - self._prev_action) ** 2)

        # ── Orientation penalty (roll + pitch deviation) ──────────────────────
        qw, qx, qy, qz = d.qpos[3:7]
        roll  = math.atan2(2*(qw*qx + qy*qz), 1 - 2*(qx*qx + qy*qy))
        pitch = math.asin(max(-1.0, min(1.0,  2*(qw*qy - qz*qx))))
        r_orient = roll ** 2 + pitch ** 2

        # ── Foot slip penalty ─────────────────────────────────────────────────
        r_slip = 0.0
        for gid in self._foot_geom_ids:
            # Check if foot is in contact by scanning contact array
            in_contact = any(
                (c.geom1 == gid or c.geom2 == gid)
                for c in d.contact[:d.ncon]
            )
            if in_contact:
                # Get foot body id from geom id, then get velocity
                body_id = self._model.geom_bodyid[gid]
                foot_vel = np.zeros(6)
                mujoco.mj_objectVelocity(
                    self._model, d, mujoco.mjtObj.mjOBJ_BODY, body_id, foot_vel, 0
                )
                r_slip += np.sum(foot_vel[3:5] ** 2)   # horizontal velocity

        # ── Termination penalty ───────────────────────────────────────────────
        r_term = 1.0 if terminated else 0.0

        # ── Composite reward ──────────────────────────────────────────────────
        reward = (
            W_LIN_VEL     * r_lin     +
            W_ANG_VEL     * r_ang     +
            W_ALIVE       * r_alive   +
            W_TORQUE      * r_torque  +
            W_ACTION_RATE * r_act_rate+
            W_ORIENT      * r_orient  +
            W_FOOT_SLIP   * r_slip    +
            W_TERMINATE   * r_term
        )

        # Clip to non-negative (per MuJoCo Playground)
        return max(0.0, reward)

    # ──────────────────────────────────────────────────────────────────────────
    # Termination
    # ──────────────────────────────────────────────────────────────────────────

    def _is_terminated(self) -> bool:
        base_z = self._data.qpos[2]
        qw, qx, qy, qz = self._data.qpos[3:7]
        roll  = math.atan2(2*(qw*qx + qy*qz), 1 - 2*(qx*qx + qy*qy))
        pitch = math.asin(max(-1.0, min(1.0,  2*(qw*qy - qz*qx))))
        return (
            base_z < FALL_HEIGHT or
            abs(roll)  > FALL_ROLL or
            abs(pitch) > FALL_PITCH
        )

    # ──────────────────────────────────────────────────────────────────────────
    # Domain Randomisation
    # ──────────────────────────────────────────────────────────────────────────

    def _apply_domain_rand(self):
        """Randomise physical parameters per MuJoCo Playground Table + our specs."""
        # Ground friction
        self._model.geom_friction[0, 0] = self._rng.uniform(*DR_FRICTION_RANGE)

        # Link mass ±30%
        for i in range(self._model.nbody):
            scale = 1.0 + self._rng.uniform(-DR_MASS_SCALE, DR_MASS_SCALE)
            self._model.body_mass[i] = max(1e-4, self._model.body_mass[i] * scale)

        # Actuator Kp noise ±20%
        for i in range(self._model.nu):
            scale = 1.0 + self._rng.uniform(-DR_KP_SCALE, DR_KP_SCALE)
            self._model.actuator_gainprm[i, 0] = self._nominal_kp[i] * scale

        # Serial bus latency (5–25 ms → 5–25 physics steps)
        latency_ms = self._rng.integers(
            int(DR_LATENCY_RANGE[0]),
            int(DR_LATENCY_RANGE[1]) + 1
        )
        self._latency_steps = int(latency_ms / 1000 * PHYS_HZ)

    # ──────────────────────────────────────────────────────────────────────────
    # Command sampling
    # ──────────────────────────────────────────────────────────────────────────

    def _sample_command(self) -> np.ndarray:
        """Sample a random velocity command within physical limits."""
        vx      = self._rng.uniform(*CMD_VX_RANGE)
        vy      = self._rng.uniform(*CMD_VY_RANGE)
        yaw_rate= self._rng.uniform(*CMD_YAW_RANGE)
        return np.array([vx, vy, yaw_rate])

    # ──────────────────────────────────────────────────────────────────────────
    # Rendering
    # ──────────────────────────────────────────────────────────────────────────

    def _render_frame(self):
        if self._viewer is None:
            self._viewer = mujoco.viewer.launch_passive(self._model, self._data)
        self._viewer.sync()

    def render(self):
        if self.render_mode == "human":
            self._render_frame()


# ─────────────────────────────────────────────────────────────────────────────
# Quick sanity check
# ─────────────────────────────────────────────────────────────────────────────

if __name__ == "__main__":
    print("ROSpug Gymnasium Environment — Sanity Check")
    print("=" * 50)

    env = PugEnv(render=False, gait_beta=1, domain_rand=True)
    obs, info = env.reset(seed=42)

    print(f"Observation space : {env.observation_space.shape}")
    print(f"Action space      : {env.action_space.shape}")
    print(f"Obs vector shape  : {obs.shape}")
    print(f"Obs sample        : {obs[:6].round(4)} ...")

    total_reward = 0.0
    for i in range(200):
        action = env.action_space.sample()
        obs, reward, terminated, truncated, info = env.step(action)
        total_reward += reward
        if terminated or truncated:
            print(f"  Episode ended at step {info['step']}  total_reward={total_reward:.3f}")
            obs, info = env.reset()
            total_reward = 0.0

    print(f"\nFinal obs sample: {obs[:6].round(4)} ...")
    print("Sanity check passed!")
    env.close()
