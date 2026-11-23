#!/usr/bin/env python3
import os

os.environ["QT_X11_NO_MITSHM"] = "1"
import math
import time
import argparse
import numpy as np

try:
    import mujoco
    import mujoco.viewer
except ImportError:
    # Allow importing CPGController on physical hardware without MuJoCo installed
    pass
# ═══════════════════════════════════════════════════════════════════════════════
# Configuration & Globals
# ═══════════════════════════════════════════════════════════════════════════════
MODEL_PATH = os.path.abspath(
    os.path.join(
        os.path.dirname(os.path.abspath(__file__)),
        "..", "..", "..", "pug_rl", "models", "pug_scene.xml",
    )
)
CTRL_RATE = 1000  # Hz
DT = 1.0 / CTRL_RATE

# Verified: at all joints=0, feet are at z=0.349 when body is at z=0.35.
SPAWN_HEIGHT = 0.016  # m — just enough clearance for feet to settle
FALL_HEIGHT = -0.005  # m — body below ground = truly fallen
FALL_PITCH = math.radians(25)
FALL_ROLL = math.radians(20)

# Joint index mapping [Hip, Thigh, Calf] — MuJoCo/leg-ordered (CPG internal state)
IDX = {
    "lf": (0, 1, 2),
    "lb": (3, 4, 5),
    "rf": (6, 7, 8),
    "rb": (9, 10, 11),
}

# Joint OUTPUT indices — Isaac Lab type-grouped ordering (all hips, all thighs, all calves).
# Matches Isaac Lab's alphabetical sort within each type:
#   lf_joint=0, lb_joint=1, rf_joint=2, rb_joint=3   (hips)
#   lf_thigh=4,  lb_thigh=5,  rf_thigh=6,  rb_thigh=7  (thighs)
#   lf_calf=8,   lb_calf=9,   rf_calf=10,  rb_calf=11  (calves)
# Used by pug_rl_node._cpg_to_joints() to WRITE ctrl[j_hip/j_thigh/j_calf],
# so that _action_to_pwm reads the correct joint value from each index.
JOINT_IDX = {
    "lf": (0, 4, 8),
    "lb": (1, 5, 9),
    "rf": (2, 6, 10),
    "rb": (3, 7, 11),
}

# Simulation-side joint sign conventions. The standalone visualizer writes these
# commands directly to its simulation joints. The RL hardware node uses
# hardware-semantic commands instead: thigh PWM polarity and calf polarity/nonlinearity
# are converted in _action_to_pwm() using the side-specific thigh mapping and calf LUTs.
HIP_SIGN = {"lf": +1, "lb": -1, "rf": +1, "rb": -1}  # Front/Back grouping
THIGH_SIGN = {"lf": -1, "lb": -1, "rf": +1, "rb": +1}
CALF_SIGN = {
    "lf": 1,
    "lb": 1,
    "rf": 1,
    "rb": 1,
}  # Isaac/visualizer sign; the deployment path intentionally uses +1 and lets calf LUTs map hardware.

# Physical output scaling (applied to the unit CPG output)
HIP_AMP = 0.00  # rad lateral hip CoM shift (disabled)
THIGH_AMP = (
    0.28  # Increased for natural fore-aft swing visibility (RL policy uses 0.35)
)
CALF_AMP = 0.46  # Front legs: moderated to match pmtg_calf_amp_max_front (keeps nose level)
CALF_STANCE_AMP_MAX = 0.35  # Keep stance flexion shallow; matches pmtg_calf_stance_amp_max
CALF_SWING_LIMIT_FRONT = 0.30  # rad; moderated front-lift bound (CALF_CTRL_SAFE_LIMITS lb/lf >= 0.4583)
CALF_SWING_LIMIT_REAR = 0.50  # rad; raised rear-lift bound (within CALF_CTRL_SAFE_LIMITS lb=0.5199, rb=0.6100)
BACK_CALF_AMP = (
    0.75  # Rear legs: raised to match pmtg_calf_amp_max_rear for obstacle/bump clearance
)
FRONT_THIGH_OFFSET = 0.0  # Disabled for simulation. Hardware uses -0.15 to compensate for rear-heavy battery.

# ── Gait definitions ──────────────────────────────────────────────────────────
GAITS = [
    {
        "name": "Trot",
        "gait_id": 1,
        "color": "\033[92m",
        "type": "Dynamic",
        "description": "Diagonal pairs (LF+RB) ↔ (RF+LB) — Hopf CPG gait_id=1",
        "period": 1.25,  # Matches cpg.py & hardware trot_period_s=1.25 (500ms nominal swing window).
        "duty_factor": 0.60,  # 60% support, 40% swing (matches RL/HW 50ms 4-leg support overlap)
        "back_calf_amp": 0.75,  # Matches BACK_CALF_AMP / pmtg_calf_amp_max_rear (peak 0.75*0.691 -> capped at 0.50)
    },
    {
        "name": "Walk",
        "gait_id": 3,
        "color": "\033[94m",
        "type": "Static",
        "description": "Sequential: RF → LB → LF → RB — Hopf CPG gait_id=3",
        "period": 1.10,
        "duty_factor": 0.75,
        "back_calf_amp": 0.90,  # lower to avoid 0.90×0.707=0.636 rad stance over-push
    },
]

# ═══════════════════════════════════════════════════════════════════════════════
# CPG Controller (Drones 2024: Hopf Oscillator Network)
# ═══════════════════════════════════════════════════════════════════════════════

# Global joint lists
_HIP_J = [0, 3, 6, 9]
_THIGH_J = [1, 4, 7, 10]
_CALF_J = [2, 5, 8, 11]

# Fixed parameters (paper §2.2 — fixed across all β)
CPG_ALPHA = 10.0  # limit-cycle convergence speed (α — lower = more stable Euler)
CPG_K_INTER = 0.15  # inter-leg coupling gain
CPG_K_INTRA = 0.5  # intra-leg thigh↔calf coupling gain

# The CPG must run as a unit oscillator (A=1.0) for stable coupling.
# Different intrinsic amplitudes without normalized coupling causes chaotic phase drift.
CPG_A = np.ones(12)
CPG_B = np.zeros(12)


def _build_phi(gait_id: int, enable_hip: bool = False, reverse: bool = False):
    """
    Construct the antisymmetric phase-coupling matrix φ (12x12).
    gait_id=1 (Trot), gait_id=2 (Amble), gait_id=3 (Walk).
    """
    phi = np.zeros((12, 12))
    adj = np.zeros((12, 12))

    # Thigh indices
    LF_t, LB_t, RF_t, RB_t = 1, 4, 7, 10

    # ── Inter-leg coupling (thighs only) ─────────────────────────────────────
    if gait_id == 1:
        # Trot: LF+RB in-phase (0), RF+LB in-phase (0). Diagonal pairs out-of-phase (π).
        phase = {LF_t: 0.0, LB_t: np.pi, RF_t: np.pi, RB_t: 0.0}
        thighs = [LF_t, LB_t, RF_t, RB_t]
        inter = {(i, j): phase[j] - phase[i] for i in thighs for j in thighs if i < j}
    else:
        # Amble / Walk: sequential LF(0)→RB(π/2)→RF(π)→LB(3π/2)
        # Shifted by -π from original so LF=0 matches Trot
        phase = {LF_t: 0.0, RB_t: np.pi / 2, RF_t: np.pi, LB_t: 3 * np.pi / 2}
        thighs = [LF_t, LB_t, RF_t, RB_t]
        inter = {(i, j): phase[j] - phase[i] for i in thighs for j in thighs if i < j}

    for (i, j), p in inter.items():
        phi[i, j] = p
        phi[j, i] = -p  # antisymmetric
        adj[i, j] = 1
        adj[j, i] = 1

    # ── Intra-leg coupling (thigh↔calf, same leg) ──────────────
    # Calf lags thigh by π/2:
    # Empirical state trajectory fitting showed calf peak occurs 1/4 cycle AFTER thigh peak.
    # This ensures the foot clears the ground before the thigh swings forward.
    # Hip is explicitly decoupled to prevent it from pulling the thigh limit cycle
    for h, t, c in [(0, 1, 2), (3, 4, 5), (6, 7, 8), (9, 10, 11)]:
        if reverse:
            # Calf lags thigh (lifts on backward swing -> robot goes backward)
            phi[t, c] = np.pi / 2
            phi[c, t] = -np.pi / 2
        else:
            # Calf must LEAD thigh by π/2 so it lifts while swinging forward!
            # phi[t, c] = -π/2 means theta_t - theta_c = -π/2  => theta_c = theta_t + π/2
            phi[t, c] = -np.pi / 2  # Thigh -> Calf
            phi[c, t] = np.pi / 2  # Calf -> Thigh

        adj[t, c] = 1
        adj[c, t] = 1
        if enable_hip:
            # Couple hip perfectly in-phase with thigh for AA turning
            phi[h, t] = 0.0
            phi[t, h] = 0.0
            adj[h, t] = 1
            adj[t, h] = 1

    return phi, adj


class CPGController:
    """
    12-oscillator Hopf network based on Eq(1) and (2) of the Drones paper.
    x_i, y_i are the state variables. y_i is mapped to the joint angle.
    """

    def __init__(self, gait_id: int, enable_hip: bool = False, reverse: bool = False):
        self.enable_hip = enable_hip
        self.reverse = reverse
        self.x = np.zeros(12)
        self.y = np.zeros(12)
        self.set_gait(gait_id)
        self._init_state(gait_id)

    def set_gait(self, gait_id: int):
        self.gait_id = gait_id

        # Look up period T from GAITS dict, compute ω = 2π / T
        gait = next(g for g in GAITS if g["gait_id"] == gait_id)
        T = gait["period"]
        self.omega = np.full(12, 2 * np.pi / T)

        # Precompute coupling matrices to vectorise the ODE update
        # Multiply by adj to prevent cos(0)=1 from densely coupling all unrelated joints!
        self.phi, self.adj = _build_phi(gait_id, self.enable_hip, self.reverse)
        self._cos_inter = self.adj * np.cos(self.phi) * CPG_K_INTER
        self._sin_inter = self.adj * np.sin(self.phi) * CPG_K_INTER

        # Scale down intra-leg coupling gain
        scale = CPG_K_INTRA / max(CPG_K_INTER, 1e-9)
        for h, t, c in [(0, 1, 2), (3, 4, 5), (6, 7, 8), (9, 10, 11)]:
            self._cos_inter[t, c] *= scale
            self._cos_inter[c, t] *= scale
            self._sin_inter[t, c] *= scale
            self._sin_inter[c, t] *= scale
            # Hip coupling removed

        np.fill_diagonal(self._cos_inter, 0.0)  # no self-coupling
        np.fill_diagonal(self._sin_inter, 0.0)
        # Removed self._init_state(beta) here to allow the ODE to smoothly transition!

    def _init_state(self, gait_id: int):
        """
        Seed oscillators with gait-appropriate relative phases ON the limit cycle.
        """
        self.x[:] = 0.0
        self.y[:] = 0.0

        # Seed ON the limit cycle so oscillators start in the correct phase basin
        LF_h, LB_h, RF_h, RB_h = 0, 3, 6, 9
        LF_t, LB_t, RF_t, RB_t = 1, 4, 7, 10
        LF_c, LB_c, RF_c, RB_c = 2, 5, 8, 11

        if gait_id == 1:  # Trot
            ph = {LF_t: 0.0, RB_t: 0.0, RF_t: np.pi, LB_t: np.pi}
            calf_ph = {LF_c: 0.0, RB_c: 0.0, RF_c: np.pi, LB_c: np.pi}
            hip_ph = {
                LF_h: np.pi / 2,
                RB_h: np.pi / 2,
                RF_h: 3 * np.pi / 2,
                LB_h: 3 * np.pi / 2,
            }
        else:  # Amble / Walk  — lateral walk sequence: RF → LB → LF → RB
            ph = {RF_t: 0.0, LB_t: np.pi / 2, LF_t: np.pi, RB_t: 3 * np.pi / 2}
            calf_ph = {RF_c: 0.0, LB_c: np.pi / 2, LF_c: np.pi, RB_c: 3 * np.pi / 2}
            hip_ph = {RF_h: np.pi / 2, LB_h: np.pi, LF_h: 3 * np.pi / 2, RB_h: 0.0}

        for idx, p0 in {**ph, **calf_ph, **hip_ph}.items():
            r0 = CPG_A[idx]  # seed AT the limit-cycle amplitude
            self.x[idx] = r0 * np.cos(p0)
            self.y[idx] = r0 * np.sin(p0)

    def step(self, dt: float) -> np.ndarray:
        """
        Euler integration of the 12-oscillator network.
        Returns the new 'y' state vector (representing joint angles).
        """
        x = self.x
        y = self.y
        b = CPG_B
        A = CPG_A
        omega = self.omega
        alpha = CPG_ALPHA

        # Precompute terms
        Y = y - b  # centred state
        r2 = x**2 + Y**2  # squared radius

        # Hopf core dynamics — CCW form, coupling as k·exp(iφ)·zⱼ
        dx = alpha * (A**2 - r2) * x - omega * Y
        dy = alpha * (A**2 - r2) * Y + omega * x  # ← +ω·x (CCW)

        # Coupling: k·exp(iφ)·zⱼ  ↔  (cos(φ)·xⱼ − sin(φ)·Yⱼ) + i·(sin(φ)·xⱼ + cos(φ)·Yⱼ)
        dx += self._cos_inter @ x - self._sin_inter @ Y
        dy += self._sin_inter @ x + self._cos_inter @ Y  # ← +cos for ẏ (CCW coupling)

        self.x = x + dx * dt
        self.y = y + dy * dt

        return self.y.copy()

    def reset(self):
        """Re-initialise state to seeded starting phases."""
        self._init_state(self.gait_id)


# ═══════════════════════════════════════════════════════════════════════════════
# Robot helpers
# ═══════════════════════════════════════════════════════════════════════════════


def reset_robot(model, data, x: float = 0.0, y: float = 0.0):
    mujoco.mj_resetData(model, data)
    data.qpos[0] = x
    data.qpos[1] = y
    data.qpos[2] = SPAWN_HEIGHT
    data.qpos[3:7] = [1.0, 0.0, 0.0, 0.0]
    mujoco.mj_forward(model, data)


class GaitVisualizer:
    def __init__(
        self,
        gait_idx: int = 0,
        turn_strategy: str = "none",
        turn_rate: float = 0.0,
        reverse: bool = False,
        k_pitch: float = None,
        k_roll: float = None,
    ):
        self.gait_idx = gait_idx
        self.turn_strategy = turn_strategy
        self.turn_rate = max(-1.0, min(1.0, turn_rate))
        self.gait = GAITS[self.gait_idx]
        self.reverse = reverse
        self.user_k_pitch = k_pitch
        self.user_k_roll = k_roll

        self.update_gains()

        enable_hip = self.turn_strategy == "aa" and self.turn_rate != 0.0
        self.cpg = CPGController(
            gait_id=self.gait["gait_id"], enable_hip=enable_hip, reverse=self.reverse
        )

        self.state = "SETTLING"
        self.state_time = 0.0
        self.turn_elapsed = 0.0  # seconds since CPG started, used for ramp-in

    def update_gains(self):
        if self.user_k_pitch is not None:
            self.k_pitch = self.user_k_pitch
        else:
            self.k_pitch = (
                0.0  # Pitch compensation removed (interferes with swing clearance)
            )

        if self.user_k_roll is not None:
            self.k_roll = self.user_k_roll
        else:
            self.k_roll = -0.4

    def next_gait(self):
        self.gait_idx = (self.gait_idx + 1) % len(GAITS)
        self.gait = GAITS[self.gait_idx]
        self.update_gains()
        self.cpg.set_gait(gait_id=self.gait["gait_id"])
        # Do not reset to SETTLING. Stay in RUNNING so the CPG smoothly interpolates.
        self.state_time = 0.0

    def needs_reset(self, data) -> bool:
        base_z = data.qpos[2]
        qw, qx, qy, qz = data.qpos[3:7]
        roll = math.atan2(2 * (qw * qx + qy * qz), 1 - 2 * (qx * qx + qy * qy))
        pitch = math.asin(max(-1.0, min(1.0, 2 * (qw * qy - qz * qx))))
        return base_z < FALL_HEIGHT or abs(roll) > FALL_ROLL or abs(pitch) > FALL_PITCH

    def print_gait_info(self):
        print("\n" + "═" * 62)
        print(
            f"  {self.gait['color']}GAIT {self.gait_idx + 1}/{len(GAITS)} — {self.gait['name'].upper()}  [{self.gait['type']}]\033[0m"
        )
        print(f"  {self.gait['description']}")
        print(
            f"  gait_id={self.gait['gait_id']}  T={self.gait['period']:.2f}s  ω={self.cpg.omega[0]:.2f} rad/s"
        )
        print(f"  CPG: α={CPG_ALPHA}  A_thigh={CPG_A[1]:.2f}  A_calf={CPG_A[2]:.2f}")
        print(f"  IMU: k_pitch={self.k_pitch:.1f}  k_roll={self.k_roll:.1f}")

        if self.turn_strategy != "none" and self.turn_rate != 0.0:
            print(
                f"  TURNING: {self.turn_strategy.upper()} strategy, rate={self.turn_rate:+.2f}"
            )

        print("  Running indefinitely (Ctrl+C to quit)")
        print("═" * 62)

    def step(self, model, data):
        self.state_time += DT

        if self.state == "SETTLING":
            if self.state_time > 0.5:
                print(f"  Standing z={data.qpos[2]:.3f}m → starting CPG")
                self.state = "RUNNING"
                self.state_time = 0.0
                self.cpg.reset()
            return np.zeros(model.nu)

        elif self.state == "RUNNING":
            self.turn_elapsed += DT
            # Ramp turn command in over 2 seconds to avoid sudden destabilisation
            turn_scale = min(1.0, self.turn_elapsed / 2.0)
            # Smooth cubic ramp-up over 1.5s so first strides are gentle
            RAMP_DURATION = 1.5  # seconds
            t_ramp = min(1.0, self.state_time / RAMP_DURATION)
            amplitude_scale = t_ramp * t_ramp * (3.0 - 2.0 * t_ramp)  # smoothstep
            theta = self.cpg.step(DT)

            # IMU Roll and Pitch Extraction
            roll, pitch = 0.0, 0.0
            if len(data.sensordata) >= 10:
                qw, qx, qy, qz = data.sensordata[6:10]
                roll = math.atan2(2 * (qw * qx + qy * qz), 1 - 2 * (qx * qx + qy * qy))
                pitch = math.asin(max(-1.0, min(1.0, 2 * (qw * qy - qz * qx))))

            ctrl = np.zeros(model.nu)
            for leg, (i_hip, i_thigh, i_calf) in IDX.items():
                hs = HIP_SIGN[leg]
                ts = THIGH_SIGN[leg]
                cs = CALF_SIGN[leg]

                curr_hip_amp = HIP_AMP
                curr_thigh_amp = THIGH_AMP * amplitude_scale

                # Base offsets computed based on Robilliard 2007
                # Stance phase occurs when knee is 0 (unflexed). This requires theta < (calf_offset / CALF_AMP).
                # To achieve a stance phase fraction of `duty_factor`, we set calf_offset = CALF_AMP * sin(pi * (duty_factor - 0.5))
                # Duty factor per gait: trot has 2 swing legs (can tolerate lower),
                # walk/amble have 1 swing leg (need more stance time for stability)
                duty_factor = self.gait.get("duty_factor", 0.65)
                calf_offset = CALF_AMP * math.sin(math.pi * (duty_factor - 0.5))
                hip_base = 0.0

                # Pitch compensation: modulate calf offset
                # If pitch > 0 (nose down), extend front legs (larger offset), retract rear legs (smaller offset)
                if self.k_pitch != 0.0:
                    if leg in ["lf", "rf"]:
                        calf_offset += self.k_pitch * pitch
                    else:
                        calf_offset -= self.k_pitch * pitch

                # Roll compensation: modulate base hip angle
                # If roll > 0 (right), right legs splay outwards (positive), left legs adduct (positive)
                if self.k_roll != 0.0:
                    if leg in ["lf", "lb"]:
                        hip_base -= self.k_roll * roll
                    else:
                        hip_base += self.k_roll * roll

                # Apply turning strategies
                if self.turn_strategy == "aa" and self.turn_rate != 0.0:
                    # Oncilla AA-amp: fore legs splay opposite to hind legs
                    # λ=+1 → LF/RF splay outward; λ=-1 → LB/RB splay inward
                    # Max safe hip cmd for 10s stability = 0.15 rad (~8.5° lateral splay)
                    AA_MAX = 0.15  # rad — safe upper bound
                    lam = 1.0 if leg in ["lf", "rf"] else -1.0
                    # Invert turn_rate so that positive means LEFT turn (matching ASL)
                    curr_hip_amp = -lam * self.turn_rate * AA_MAX * turn_scale

                elif self.turn_strategy == "asl" and self.turn_rate != 0.0:
                    # Scale inside-leg stride down; clamp so it never goes below 30% of full stride
                    reduction = min(0.7, abs(self.turn_rate)) * turn_scale
                    if self.turn_rate > 0 and leg in [
                        "lf",
                        "lb",
                    ]:  # turn left → shorten left
                        curr_thigh_amp *= 1.0 - reduction
                    elif self.turn_rate < 0 and leg in [
                        "rf",
                        "rb",
                    ]:  # turn right → shorten right
                        curr_thigh_amp *= 1.0 - reduction

                elif self.turn_strategy == "tank" and self.turn_rate != 0.0:
                    # Tank / Skid-steer turn: invert the stride of the inside legs to spin in place
                    # Because reversing the stride flips the hip-phase relationship, we invert the rate to keep +1.0 = left
                    tank_rate = -self.turn_rate

                    if tank_rate > 0 and leg in [
                        "lf",
                        "lb",
                    ]:  # turn left → reverse left
                        curr_thigh_amp *= 1.0 - 2.0 * tank_rate * turn_scale
                    elif tank_rate < 0 and leg in [
                        "rf",
                        "rb",
                    ]:  # turn right → reverse right
                        curr_thigh_amp *= 1.0 - 2.0 * abs(tank_rate) * turn_scale

                    # Pure skid-steer binds up the legs due to lateral friction.
                    # We must also apply AA-style hip splay so the legs step in an arc!
                    AA_MAX = 0.15
                    lam = 1.0 if leg in ["lf", "rf"] else -1.0
                    curr_hip_amp = -lam * tank_rate * AA_MAX * turn_scale

                # Hip: lateral balance shift + roll stabilization
                ctrl[i_hip] = hs * (curr_hip_amp * theta[i_hip]) + hip_base
                # Thigh: fore-aft swing + nominal forward offset for front legs
                thigh_offset = FRONT_THIGH_OFFSET if leg in ["lf", "rf"] else 0.0
                ctrl[i_thigh] = ts * (curr_thigh_amp * theta[i_thigh] + thigh_offset)
                # Calf: knee flexion with stance hold.
                # back_calf_amp is per-gait: trot needs higher amp for swing, walk lower to avoid stance over-push
                c_amp = (
                    CALF_AMP
                    if leg in ["lf", "rf"]
                    else self.gait.get("back_calf_amp", BACK_CALF_AMP)
                )
                c_amp *= amplitude_scale
                calf_offset_leg = (
                    c_amp * math.sin(math.pi * (duty_factor - 0.5))
                    if c_amp > 0
                    else 0.0
                )
                # Use raw positive swing magnitude for detection (theta > offset/c_amp)
                swing_magnitude = max(0.0, c_amp * abs(theta[i_calf]) - calf_offset_leg)
                if swing_magnitude > 0.0 and theta[i_calf] > 0.0:
                    # Swing phase (positive half-cycle for all legs in their natural CPG phase)
                    swing_limit = (
                        CALF_SWING_LIMIT_FRONT
                        if leg in ("lf", "rf")
                        else CALF_SWING_LIMIT_REAR
                    )
                    ctrl[i_calf] = cs * min(swing_magnitude, swing_limit)
                else:
                    # Stance phase: hold a fixed bent position to support body weight
                    # Cap stance flexion independently of swing amplitude to protect knee clearance.
                    stance_cmd = min(
                        calf_offset_leg,
                        CALF_STANCE_AMP_MAX * math.sin(math.pi * (duty_factor - 0.5)),
                        0.20,  # match PMTG_CALF_STANCE_CTRL_LIMIT
                    )
                    ctrl[i_calf] = cs * (-stance_cmd)

            return ctrl

        return np.zeros(model.nu)


def main():
    from pug_env import (
        SENSOR_LIDAR_SLICE,
        LIDAR_SECTORS,
        LIDAR_SUBRAYS,
        LIDAR_REAR_MASK,
        LIDAR_CLIP_MAX,
        LIDAR_CLIP_MIN,
        LIDAR_NOISY_DIST,
        LIDAR_NOISE_MAX,
    )

    parser = argparse.ArgumentParser(description="Visualize Hopf CPG gaits for ROSpug")
    parser.add_argument(
        "--gait",
        type=str,
        choices=["trot", "walk", "all"],
        default="walk",
        help="Gait to visualize",
    )
    parser.add_argument(
        "--turn-strategy",
        type=str,
        choices=["none", "asl", "aa", "tank"],
        default="none",
        help="Turning strategy to test",
    )
    parser.add_argument(
        "--turn-rate",
        type=float,
        default=0.0,
        help="Turn rate from -1.0 (right) to 1.0 (left)",
    )
    parser.add_argument(
        "--headless",
        action="store_true",
        help="Run without GUI viewer (auto-enabled when DISPLAY is unset)",
    )
    parser.add_argument(
        "--reverse",
        action="store_true",
        help="Walk backward by reversing CPG intra-leg phase coupling",
    )
    parser.add_argument(
        "--duration",
        type=float,
        default=0.0,
        help="Headless run duration in seconds (0 = infinite, Ctrl+C to stop)",
    )
    parser.add_argument(
        "--k-pitch",
        type=float,
        default=None,
        help="Proportional gain for IMU-based pitch stabilization (modulates calf extension)",
    )
    parser.add_argument(
        "--k-roll",
        type=float,
        default=None,
        help="Proportional gain for IMU-based roll stabilization (modulates hip splay)",
    )
    parser.add_argument(
        "--com-offset-x",
        type=float,
        default=0.0,
        help="Shift the base torso Center of Mass in X direction (meters) to test asymmetry",
    )
    parser.add_argument(
        "--com-offset-y",
        type=float,
        default=0.0,
        help="Shift the base torso Center of Mass in Y direction (meters) to test asymmetry",
    )
    args = parser.parse_args()

    # Auto-detect headless: no DISPLAY env var means no X11 available
    if not args.headless and not os.environ.get("DISPLAY"):
        print(
            "[INFO] No DISPLAY detected — switching to --headless mode automatically."
        )
        args.headless = True

    print(f"Loading: {MODEL_PATH}")
    model = mujoco.MjModel.from_xml_path(MODEL_PATH)

    if args.com_offset_x != 0.0 or args.com_offset_y != 0.0:
        if model.nbody > 1:
            model.body_ipos[1, 0] += args.com_offset_x
            model.body_ipos[1, 1] += args.com_offset_y
            print(
                f"  [Sim] Applied CoM offset: X={args.com_offset_x:.3f}m, Y={args.com_offset_y:.3f}m"
            )

    data = mujoco.MjData(model)

    # Physics are now correctly defined in the XML (source of truth)
    model.opt.timestep = DT

    print(f"  Joints: {model.njnt}  Actuators: {model.nu}")
    if model.nu > 0:
        print(
            f"  Actuator kp={model.actuator_gainprm[0][0]}  damping={model.dof_damping[0]}"
        )

    gait_idx = 0
    if args.gait != "all":
        gait_idx = next(
            i for i, g in enumerate(GAITS) if g["name"].lower() == args.gait
        )

    viz = GaitVisualizer(
        gait_idx=gait_idx,
        turn_strategy=args.turn_strategy,
        turn_rate=args.turn_rate,
        reverse=args.reverse,
        k_pitch=args.k_pitch,
        k_roll=args.k_roll,
    )
    reset_robot(model, data)
    viz.print_gait_info()

    if args.headless:
        # ── Headless simulation loop (no viewer, OSMesa rendering) ───────────
        print("[headless] Running physics-only simulation (no GUI). Ctrl+C to stop.")
        reset_count = 0
        last_print_sim = 0.0
        sim_time = 0.0
        t0 = time.time()

        try:
            while True:
                ctrl = viz.step(model, data)
                data.ctrl[:] = ctrl
                mujoco.mj_step(model, data)
                sim_time += DT

                if viz.needs_reset(data):
                    reset_count += 1
                    bx, by = data.qpos[0], data.qpos[1]
                    print(f"  [reset #{reset_count}] at ({bx:.2f}, {by:.2f})")
                    reset_robot(model, data, x=0, y=0)
                    viz.state = "SETTLING"
                    viz.state_time = 0.0

                if (
                    args.gait == "all"
                    and viz.state == "RUNNING"
                    and viz.state_time > 4.0
                ):
                    viz.next_gait()
                    viz.print_gait_info()

                # Print telemetry every 1 s of simulation time
                if sim_time - last_print_sim >= 1.0:
                    bx, by, bz = data.qpos[0], data.qpos[1], data.qpos[2]
                    print(
                        f"  [T={sim_time:6.1f}s] pos=({bx:.3f}, {by:.3f}, {bz:.3f})  "
                        f"resets={reset_count}",
                        flush=True,
                    )

                    if len(data.sensordata) >= SENSOR_LIDAR_SLICE.stop:
                        accel = data.sensordata[0:3]
                        gyro = data.sensordata[3:6]
                        # Fetch raw 60 sub-rays
                        raw_lidar = data.sensordata[SENSOR_LIDAR_SLICE].copy()
                        raw_lidar[raw_lidar < 0] = LIDAR_CLIP_MAX
                        # Min-pool 5 sub-rays per sector
                        lidar_data = raw_lidar.reshape(
                            LIDAR_SECTORS, LIDAR_SUBRAYS
                        ).min(axis=1)

                        for i in range(LIDAR_SECTORS):
                            if i in LIDAR_REAR_MASK:
                                lidar_data[i] = LIDAR_CLIP_MAX
                                continue
                            if lidar_data[i] < LIDAR_NOISY_DIST:
                                noise_std = LIDAR_NOISE_MAX * max(
                                    0.0, 1.0 - (lidar_data[i] / LIDAR_NOISY_DIST)
                                )
                                lidar_data[i] += np.random.normal(0, noise_std)
                            if (
                                lidar_data[i] < LIDAR_CLIP_MIN
                                or lidar_data[i] > LIDAR_CLIP_MAX
                            ):
                                lidar_data[i] = LIDAR_CLIP_MAX

                        lidar_str = " ".join([f"{v:.1f}" for v in lidar_data])
                        print(
                            f"  [Sensors] Accel: [{accel[0]:.2f} {accel[1]:.2f} {accel[2]:.2f}] "
                            f"| Gyro: [{gyro[0]:.2f} {gyro[1]:.2f} {gyro[2]:.2f}] "
                            f"| LiDAR: [{lidar_str}]",
                            flush=True,
                        )
                    last_print_sim = sim_time

                # Honour --duration if specified
                if args.duration > 0 and sim_time >= args.duration:
                    print(
                        f"[headless] Done — ran {sim_time:.1f}s simulation in "
                        f"{time.time()-t0:.1f}s wall-clock."
                    )
                    break

        except KeyboardInterrupt:
            print(f"\n[headless] Stopped at T={sim_time:.1f}s  resets={reset_count}")

    else:
        # ── Interactive viewer loop ──────────────────────────────────────────
        viewer = mujoco.viewer.launch_passive(model, data)

        reset_count = 0
        last_print = time.time()
        last_render = time.time()

        try:
            while viewer.is_running():
                step_start = time.time()

                ctrl = viz.step(model, data)
                data.ctrl[:] = ctrl
                mujoco.mj_step(model, data)

                if viz.needs_reset(data):
                    reset_count += 1
                    bx, by = data.qpos[0], data.qpos[1]
                    print(f"  [reset #{reset_count}] at ({bx:.2f}, {by:.2f})")
                    reset_robot(model, data, x=0, y=0)
                    viz.state = "SETTLING"
                    viz.state_time = 0.0

                if (
                    args.gait == "all"
                    and viz.state == "RUNNING"
                    and viz.state_time > 4.0
                ):
                    viz.next_gait()
                    viz.print_gait_info()

                # Throttle render calls to 60 FPS to prevent locking the physics thread
                if time.time() - last_render >= 1.0 / 60.0:
                    viewer.sync()
                    last_render = time.time()

                # Print sensor data every 1 second
                if time.time() - last_print >= 1.0:
                    if len(data.sensordata) >= SENSOR_LIDAR_SLICE.stop:
                        accel = data.sensordata[0:3]
                        gyro = data.sensordata[3:6]
                        raw_lidar = data.sensordata[SENSOR_LIDAR_SLICE].copy()
                        raw_lidar[raw_lidar < 0] = LIDAR_CLIP_MAX
                        lidar_data = raw_lidar.reshape(
                            LIDAR_SECTORS, LIDAR_SUBRAYS
                        ).min(axis=1)

                        for i in range(LIDAR_SECTORS):
                            if i in LIDAR_REAR_MASK:
                                lidar_data[i] = LIDAR_CLIP_MAX
                                continue
                            if lidar_data[i] < LIDAR_NOISY_DIST:
                                noise_std = LIDAR_NOISE_MAX * max(
                                    0.0, 1.0 - (lidar_data[i] / LIDAR_NOISY_DIST)
                                )
                                lidar_data[i] += np.random.normal(0, noise_std)
                            if (
                                lidar_data[i] < LIDAR_CLIP_MIN
                                or lidar_data[i] > LIDAR_CLIP_MAX
                            ):
                                lidar_data[i] = LIDAR_CLIP_MAX

                        lidar_str = " ".join([f"{v:.1f}" for v in lidar_data])
                        print(
                            f"  [Sensors] Accel: [{accel[0]:.2f} {accel[1]:.2f} {accel[2]:.2f}] "
                            f"| Gyro: [{gyro[0]:.2f} {gyro[1]:.2f} {gyro[2]:.2f}] "
                            f"| LiDAR (12): [{lidar_str}]"
                        )
                    last_print = time.time()

                # Accurate sub-millisecond pacing without starving X11/Render threads
                while time.time() - step_start < DT:
                    time.sleep(0)

        except KeyboardInterrupt:
            pass
        finally:
            viewer.close()


if __name__ == "__main__":
    main()
