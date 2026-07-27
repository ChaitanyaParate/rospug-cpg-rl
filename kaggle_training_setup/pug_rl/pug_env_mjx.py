import jax
from jax import numpy as jnp
from typing import Tuple, Optional
import mujoco
from mujoco import mjx
from brax.envs.base import PipelineEnv, State
import os
import math

from pug_rl.cpg_mjx import (
    cpg_step, get_init_state, 
    TROT_COS_INTER, TROT_SIN_INTER, TROT_OMEGA,
    WALK_COS_INTER, WALK_SIN_INTER, WALK_OMEGA
)

# ── Constants ────────────────────────────────────────────────────────────
MODEL_PATH = os.path.join(os.path.dirname(__file__), "models", "pug_scene.xml")

CTRL_HZ     = 50
PHYS_HZ     = 200    # Drastically reduced: SUBSTEPS = 4. Huge compilation speedup.
SUBSTEPS    = PHYS_HZ // CTRL_HZ
DT_PHYS     = 1.0 / PHYS_HZ
DT_CTRL     = 1.0 / CTRL_HZ

MAX_STEPS   = 750
SPAWN_HEIGHT = 0.016

THIGH_DELTA_SCALE  = 0.25
HIP_DELTA_SCALE    = 0.15

K_PITCH = 1.5
K_ROLL  = -0.8

OBS_DIM = 65

W_LIN_VEL       =  1.0
W_FWD_VEL       =  2.5
W_ANG_VEL       =  0.5
W_ALIVE         =  0.01
W_UPRIGHT       =  2.0
W_ROLL          = -3.0
W_PITCH         = -3.0
W_YAW_DRIFT     = -0.8
W_LATERAL_DRIFT = -1.5
W_TORQUE        = -2e-4
W_CALF_TORQUE   = -0.18
W_ACTION_RATE   = -0.05
W_ACTION_MAG    = -0.15
W_FOOT_SLIP     = -0.05
W_TERMINATE     = -100.0

KP = 25.0

# Ranges for command sampling
CMD_VX_RANGE  = (-0.1,  0.40)
CMD_VY_RANGE  = (-0.1,  0.1)
CMD_YAW_RANGE = (-0.4,  0.4)

# HW characterization
HW_GYRO_BIAS_RAD_S  = jnp.array([0.01169, -0.00525, -0.00133])
HW_GYRO_NOISE_STD   = jnp.array([0.00229,  0.01423,  0.00261])
HW_ACCEL_BIAS_MS2   = jnp.array([0.046,    0.589,    0.052])
HW_ACCEL_NOISE_STD  = jnp.array([0.238,    0.033,    0.162])
HW_RPY_NOISE_STD_WALK = jnp.array([0.05, 0.05, 0.0])

FALL_HEIGHT = -0.005
FALL_PITCH  = 25.0 * jnp.pi / 180.0
FALL_ROLL   = 20.0 * jnp.pi / 180.0

LIDAR_SECTORS   = 12
LIDAR_SUBRAYS   = 5
LIDAR_REAR_MASK = jnp.array([4, 5, 6, 7, 8])
LIDAR_CLIP_MIN  = 0.2
LIDAR_CLIP_MAX  = 12.0
LIDAR_NOISY_DIST = 3.0
LIDAR_NOISE_MAX = 0.15

# DR Ranges
DR_FRICTION_RANGE = (0.3, 1.0)
DR_MASS_SCALE     = 0.30
DR_KP_SCALE       = 0.20
DR_LATENCY_RANGE  = (17, 31)

# Base offsets
HIP_AMP    = 0.00
THIGH_AMP  = 0.25
CALF_AMP   = 0.50
FRONT_THIGH_OFFSET = 0.15

# Joint indices: 0:lf_hip, 1:lf_thigh, 2:lf_calf, 3:lb_hip ...
HIP_IDX   = jnp.array([0, 3, 6, 9])
THIGH_IDX = jnp.array([1, 4, 7, 10])
CALF_IDX  = jnp.array([2, 5, 8, 11])

HIP_SIGN   = jnp.array([-1, -1, 1, 1])
THIGH_SIGN = jnp.array([-1, -1, 1, 1])
CALF_SIGN  = jnp.array([-1, -1, 1, 1])
FRONT_MASK = jnp.array([1, 0, 1, 0]) # 1 for lf, rf
LEFT_MASK  = jnp.array([1, 1, 0, 0]) # 1 for lf, lb

# Helper to load MJX Model
def get_mjx_model():
    m = mujoco.MjModel.from_xml_path(MODEL_PATH)
    m.opt.timestep = DT_PHYS
    # Use CG solver for better MJX hardware stability
    m.opt.solver = mujoco.mjtSolver.mjSOL_CG
    m.opt.iterations = 20   # Reduced from 50: major compilation speedup
    m.opt.ls_iterations = 5
    
    return mjx.put_model(m)

class PugEnvMJX(PipelineEnv):
    def __init__(self, domain_rand: bool = True, **kwargs):
        # mjx_model needs to be stored
        self.mj_model = get_mjx_model()
        kwargs.pop('backend', None)
        super().__init__(self.mj_model, backend='mjx', **kwargs)
        
        self.domain_rand = domain_rand
        
        # Max latency buffer length: ceil(31ms / 1ms) + 1 = 32
        self.max_latency_steps = int(DR_LATENCY_RANGE[1] / 1000.0 * PHYS_HZ) + 1
        
        # Store some IDs
        self.calf_act_ids = jnp.array([2, 5, 8, 11])
        
        # Foot geom IDs
        # To get these in MJX, we can look up from standard MuJoCo
        m = mujoco.MjModel.from_xml_path(MODEL_PATH)
        self.foot_geom_ids = jnp.array([
            mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, "lf_foot"),
            mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, "lb_foot"),
            mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, "rf_foot"),
            mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, "rb_foot")
        ])
        
        self.nominal_kp = jnp.array(m.actuator_gainprm[:, 0])

    @property
    def action_size(self) -> int:
        # [delta_thigh × 4, delta_hip × 4, alpha]
        return 9

    @property
    def observation_size(self) -> int:
        return OBS_DIM  # 65

    def reset(self, rng: jax.Array) -> State:
        # Split rng
        rng, rng_qpos, rng_cmd, rng_dr, rng_imu_gyro, rng_imu_acc, rng_imu_rpy = jax.random.split(rng, 7)
        
        # Reset physics to spawn pose
        qpos = self.sys.qpos0
        qpos = qpos.at[2].set(SPAWN_HEIGHT)
        qpos = qpos.at[3:7].set(jnp.array([1.0, 0.0, 0.0, 0.0]))
        qpos = qpos.at[7:].add(jax.random.uniform(rng_qpos, shape=(12,), minval=-0.087, maxval=0.087))
        qvel = jnp.zeros(self.sys.nv)
        
        # Initialize pipeline state
        data = self.pipeline_init(qpos, qvel)
        
        # Command velocity
        cmd_vx = jax.random.uniform(rng_cmd, minval=CMD_VX_RANGE[0], maxval=CMD_VX_RANGE[1])
        cmd_vy = jax.random.uniform(rng_cmd, minval=CMD_VY_RANGE[0], maxval=CMD_VY_RANGE[1])
        cmd_yaw = jax.random.uniform(rng_cmd, minval=CMD_YAW_RANGE[0], maxval=CMD_YAW_RANGE[1])
        cmd_vel = jnp.array([cmd_vx, cmd_vy, cmd_yaw])
        
        # Domain Randomization parameters stored in info dict
        imu_gyro_bias = jnp.where(
            self.domain_rand,
            HW_GYRO_BIAS_RAD_S + jax.random.normal(rng_imu_gyro, (3,)) * HW_GYRO_NOISE_STD,
            jnp.zeros(3)
        )
        imu_accel_bias = jnp.where(
            self.domain_rand,
            jnp.clip(HW_ACCEL_BIAS_MS2[:2] + jax.random.normal(rng_imu_acc, (2,)) * HW_ACCEL_NOISE_STD[:2], -1.5, 1.5),
            jnp.zeros(2)
        )
        
        rpy_noise_scale = jax.random.uniform(rng_imu_rpy, minval=0.0, maxval=1.5)
        imu_rpy_noise_std = jnp.where(
            self.domain_rand,
            HW_RPY_NOISE_STD_WALK * rpy_noise_scale,
            jnp.zeros(3)
        )
        
        latency_steps = jnp.where(
            self.domain_rand,
            jax.random.randint(rng_dr, (), int(DR_LATENCY_RANGE[0]), int(DR_LATENCY_RANGE[1]) + 1) * PHYS_HZ // 1000,
            24 # nominal 24ms
        )
        
        # Init CPG
        trot_x, trot_y = get_init_state(1)
        walk_x, walk_y = get_init_state(3)
        
        # Init Latency Buffer
        latency_buf = jnp.zeros((self.max_latency_steps, 8))
        
        # NOTE: Removed warmup_step scan completely to drastically cut reset() compilation time.
        # The robot will just spawn at SPAWN_HEIGHT and fall naturally during the first few steps.
        
        # FIX: ALL values must be JAX arrays (not Python ints) for lax.scan compatibility
        info = {
            "step": jnp.int32(0),
            "cmd_vel": cmd_vel,
            "imu_gyro_bias": imu_gyro_bias,
            "imu_accel_bias": imu_accel_bias,
            "imu_rpy_noise_std": imu_rpy_noise_std,
            "latency_steps": latency_steps,
            "latency_buf": latency_buf,
            "latency_idx": jnp.int32(0),
            "trot_x": trot_x,
            "trot_y": trot_y,
            "walk_x": walk_x,
            "walk_y": walk_y,
            "prev_action": jnp.zeros(9),
            "rng": rng,
            "base_z": data.qpos[2],
        }
        
        obs = self._get_obs(data, info, rng)
        reward, done = jnp.zeros(2)
        metrics = {}
        
        return State(data, obs, reward, done, metrics, info)

    def step(self, state: State, action: jax.Array) -> State:
        # Split rng for noise — use direct access, not .get()
        rng, obs_rng = jax.random.split(state.info["rng"])
        state.info["rng"] = rng
        
        action = jnp.clip(action, -1.0, 1.0)
        
        delta_thigh = action[:4] * THIGH_DELTA_SCALE
        delta_hip   = action[4:8] * HIP_DELTA_SCALE
        alpha       = (action[8] + 1.0) / 2.0
        
        omega_blend = alpha * TROT_OMEGA + (1.0 - alpha) * WALK_OMEGA
        
        # Latency buffer update
        buf = state.info["latency_buf"]
        idx = state.info["latency_idx"]
        lat_steps = state.info["latency_steps"]
        
        new_entry = jnp.concatenate([delta_thigh, delta_hip])
        buf = buf.at[idx].set(new_entry)
        
        # Read from delayed index
        read_idx = (idx - lat_steps) % self.max_latency_steps
        delayed_action = buf[read_idx]
        
        d_thigh_delayed = delayed_action[:4]
        d_hip_delayed   = delayed_action[4:8]
        
        # Step physics inside a scan
        def physics_substep(carry, _):
            data, t_x, t_y, w_x, w_y = carry
            
            t_x, t_y = cpg_step(t_x, t_y, omega_blend, DT_PHYS, TROT_COS_INTER, TROT_SIN_INTER)
            w_x, w_y = cpg_step(w_x, w_y, omega_blend, DT_PHYS, WALK_COS_INTER, WALK_SIN_INTER)
            
            ctrl_trot = self._cpg_to_joints(data, t_y, d_thigh_delayed, d_hip_delayed, state.info["cmd_vel"])
            ctrl_walk = self._cpg_to_joints(data, w_y, d_thigh_delayed, d_hip_delayed, state.info["cmd_vel"])
            
            ctrl = alpha * ctrl_trot + (1.0 - alpha) * ctrl_walk
            
            data = data.replace(ctrl=ctrl)
            data = self.pipeline_step(data, ctrl)
            
            # FIX: Return None instead of data to avoid stacking 20 MJX Data objects (~5GB)
            return (data, t_x, t_y, w_x, w_y), None

        # FIX: Unroll the physics loop! jax.lax.scan creates dynamic loops that ruin execution speed
        # without autotuning. A Python for-loop forces XLA to fuse the 4 physics substeps into one kernel!
        curr_state = (state.pipeline_state, state.info["trot_x"], state.info["trot_y"], state.info["walk_x"], state.info["walk_y"])
        for _ in range(SUBSTEPS):
            curr_state, _ = physics_substep(curr_state, None)
        (data, t_x, t_y, w_x, w_y) = curr_state
        
        # Update info
        state.info.update({
            "step": state.info["step"] + 1,
            "latency_buf": buf,
            "latency_idx": (idx + 1) % self.max_latency_steps,
            "trot_x": t_x,
            "trot_y": t_y,
            "walk_x": w_x,
            "walk_y": w_y,
            "prev_action": action,
            "base_z": data.qpos[2]
        })
        
        obs = self._get_obs(data, state.info, obs_rng)
        
        done = self._is_terminated(data)
        done = jnp.logical_or(done, state.info["step"] >= MAX_STEPS)
        done = done.astype(jnp.float32)
        
        reward = self._compute_reward(data, action, state.info, done)
        
        return state.replace(pipeline_state=data, obs=obs, reward=reward, done=done)

    def _get_roll_pitch(self, data: mjx.Data) -> Tuple[jax.Array, jax.Array]:
        qw, qx, qy, qz = data.qpos[3:7]
        roll  = jnp.arctan2(2 * (qw * qx + qy * qz), 1 - 2 * (qx * qx + qy * qy))
        pitch = jnp.arcsin(jnp.clip(2 * (qw * qy - qz * qx), -1.0, 1.0))
        return roll, pitch

    def _cpg_to_joints(self, data: mjx.Data, theta: jax.Array, delta_thigh: jax.Array, delta_hip: jax.Array, cmd_vel: jax.Array) -> jax.Array:
        roll, pitch = self._get_roll_pitch(data)
        
        curr_thigh_amp = THIGH_AMP + delta_thigh
        curr_hip_amp   = delta_hip
        
        # dynamic duty factor
        dynamic_duty_factor = jnp.clip(0.75 - 0.5 * jnp.abs(cmd_vel[0]), 0.40, 0.75)
        base_calf_offset = CALF_AMP * jnp.sin(jnp.pi * (dynamic_duty_factor - 0.5))
        
        # pitch correction
        calf_offset = base_calf_offset + jnp.where(FRONT_MASK, K_PITCH * pitch, -K_PITCH * pitch)
        
        # roll correction
        hip_base = jnp.where(LEFT_MASK, -K_ROLL * roll, K_ROLL * roll)
        
        ctrl = jnp.zeros(12)
        ctrl = ctrl.at[HIP_IDX].set(HIP_SIGN * (curr_hip_amp * theta[HIP_IDX]) + hip_base)
        thigh_offset = jnp.where(FRONT_MASK, FRONT_THIGH_OFFSET, 0.0)
        ctrl = ctrl.at[THIGH_IDX].set(THIGH_SIGN * (curr_thigh_amp * theta[THIGH_IDX] + thigh_offset))
        ctrl = ctrl.at[CALF_IDX].set(CALF_SIGN * jnp.maximum(0.0, CALF_AMP * theta[CALF_IDX] - calf_offset))
        
        return ctrl

    def _get_obs(self, data: mjx.Data, info: dict, rng: jax.Array) -> jax.Array:
        rng_r, rng_p = jax.random.split(rng, 2)
        
        roll, pitch = self._get_roll_pitch(data)
        qw, qx, qy, qz = data.qpos[3:7]
        yaw = jnp.arctan2(2*(qw*qz + qx*qy), 1 - 2*(qy*qy + qz*qz))
        
        rpy_noise = info["imu_rpy_noise_std"]
        roll_noisy = roll + jax.random.normal(rng_r) * rpy_noise[0]
        pitch_noisy = pitch + jax.random.normal(rng_p) * rpy_noise[1]
        
        # sensordata format: [0:3] accel, [3:6] gyro, [6:10] quat, [10:13] linvel, [13:73] lidar
        gyro = data.sensordata[3:6] + info["imu_gyro_bias"]
        linvel = data.sensordata[10:13]
        
        jpos = data.qpos[7:19]
        jvel = data.qvel[6:18]
        
        prev_action = info["prev_action"]
        cmd_vel = info["cmd_vel"]
        
        lidar = jnp.full((60,), 13.4) # MOCK LiDAR to skip XLA raycast compile
        lidar_filtered = self._process_lidar(lidar, rng)
        
        t_y = info["trot_y"]
        t_x = info["trot_x"]
        
        # FIX: Vectorized CPG phase computation (avoids Python for-loop over JAX arrays)
        thigh_phases = jnp.arctan2(t_y[THIGH_IDX], t_x[THIGH_IDX])  # shape (4,)
        cpg_phase = jnp.stack([jnp.sin(thigh_phases), jnp.cos(thigh_phases)], axis=-1).ravel()  # shape (8,)
        
        obs = jnp.concatenate([
            jnp.array([roll_noisy, pitch_noisy, yaw]),
            gyro,
            linvel,
            jpos,
            jvel,
            prev_action,
            cmd_vel,
            lidar_filtered,
            cpg_phase
        ])
        
        return obs

    def _process_lidar(self, raw: jax.Array, rng: jax.Array) -> jax.Array:
        r = jnp.where(raw < 0, LIDAR_CLIP_MAX, raw)
        sectors = r.reshape(LIDAR_SECTORS, LIDAR_SUBRAYS)
        out = sectors.min(axis=1)
        
        # Mask rear
        out = out.at[LIDAR_REAR_MASK].set(LIDAR_CLIP_MAX)
        
        # Add noise
        noise_std = LIDAR_NOISE_MAX * jnp.maximum(0.0, 1.0 - out / LIDAR_NOISY_DIST)
        noise = jax.random.normal(rng, (LIDAR_SECTORS,)) * noise_std
        out = jnp.where(out < LIDAR_NOISY_DIST, out + noise, out)
        
        out = jnp.clip(out, LIDAR_CLIP_MIN, LIDAR_CLIP_MAX)
        return out

    def _is_terminated(self, data: mjx.Data) -> jax.Array:
        base_z = data.qpos[2]
        roll, pitch = self._get_roll_pitch(data)
        
        cond = (base_z < FALL_HEIGHT) | (jnp.abs(roll) > FALL_ROLL) | (jnp.abs(pitch) > FALL_PITCH)
        return cond

    def _compute_reward(self, data: mjx.Data, action: jax.Array, info: dict, done: jax.Array) -> jax.Array:
        cmd = info["cmd_vel"]
        vxy = data.sensordata[10:12]
        lin_err = jnp.sum((cmd[:2] - vxy)**2)
        r_lin = jnp.exp(-lin_err / 0.15)
        
        r_fwd = jnp.maximum(0.0, vxy[0])
        
        gyro = data.sensordata[3:6]
        ang_err = (cmd[2] - gyro[2])**2
        r_ang = jnp.exp(-ang_err / 0.25)
        
        r_alive = jnp.where(done > 0.5, 0.0, 1.0)
        
        roll, pitch = self._get_roll_pitch(data)
        r_upright = jnp.exp(-(roll**2 + pitch**2) / 0.01)
        
        r_roll = jnp.abs(roll)
        r_pitch = jnp.abs(pitch)
        
        qw, qx, qy, qz = data.qpos[3:7]
        yaw = jnp.arctan2(2*(qw*qz + qx*qy), 1 - 2*(qy*qy + qz*qz))
        r_yaw_drift = jnp.abs(yaw)
        
        r_lat = jnp.abs(vxy[1])
        
        r_torque = jnp.sum(data.actuator_force**2)
        
        # Calf joint positions: joints are at qpos[7..18], CALF_IDX = [2, 5, 8, 11]
        calf_qpos = data.qpos[7 + CALF_IDX]
        
        calf_ctrl = data.ctrl[self.calf_act_ids]
        unsat = KP * (calf_ctrl - calf_qpos)
        r_calf_torque = jnp.sum(unsat**2)
        
        r_act_rate = jnp.sum((action - info["prev_action"])**2)
        r_act_mag = jnp.sum(action**2)
        
        # Foot slip: disabled for MJX (raycasting/contact not vmappable)
        r_slip = 0.0
        
        r_term = done
        
        reward = (
            W_LIN_VEL * r_lin +
            W_FWD_VEL * r_fwd +
            W_ANG_VEL * r_ang +
            W_ALIVE * r_alive +
            W_UPRIGHT * r_upright +
            W_ROLL * r_roll +
            W_PITCH * r_pitch +
            W_YAW_DRIFT * r_yaw_drift +
            W_LATERAL_DRIFT * r_lat +
            W_TORQUE * r_torque +
            W_CALF_TORQUE * r_calf_torque +
            W_ACTION_RATE * r_act_rate +
            W_ACTION_MAG * r_act_mag +
            W_FOOT_SLIP * r_slip +
            W_TERMINATE * r_term
        )
        
        return jnp.maximum(0.0, reward)
