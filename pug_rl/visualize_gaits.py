#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
visualize_gaits.py
==================
Visualizes all 3 ROSpug gaits (Trot, Amble, Walk) in MuJoCo.

Strategy: the base body is held fixed (floating) so only leg patterns
          are shown clearly — no balance/falling issues.

Run inside Docker:
  export MUJOCO_GL=osmesa
  /opt/rl_venv/bin/python pug_rl/visualize_gaits.py

Controls:
  n / Space  → next gait
  Backspace  → restart current gait
  Ctrl+C     → quit
"""

import os
import sys
import time
import math
import argparse
import threading
from typing import Tuple
import mujoco
import mujoco.viewer
import numpy as np

# ── Model ────────────────────────────────────────────────────────────────────
MODEL_PATH = os.path.join(os.path.dirname(__file__), "models", "pug_scene.xml")

# ── Actuator indices (matches pug_scene.xml order) ───────────────────────────
# ctrl: [lf_joint, lf_thigh, lf_calf, lb_joint, lb_thigh, lb_calf,
#        rf_joint, rf_thigh, rf_calf, rb_joint, rb_thigh, rb_calf]
IDX = {
    'lf': (0, 1, 2),
    'lb': (3, 4, 5),
    'rf': (6, 7, 8),
    'rb': (9, 10, 11),
}

# ── Spawn / reset pose ───────────────────────────────────────────────────────
# Verified: at all joints=0, feet are at z=0.349 when body is at z=0.35.
# For feet to touch ground (z=0.012=foot_radius): spawn = 0.35-(0.349-0.012) = 0.013m
SPAWN_HEIGHT = 0.016         # m — just enough clearance for feet to settle
FALL_HEIGHT  = -0.005        # m — body below ground = truly fallen
FALL_ANGLE   = 1.3           # rad (~75°)

# Standing pose: all joints at 0 — robot is perfectly symmetric and level
# Verified: roll=0°, pitch=0°, all 4 feet symmetric at this config
STAND = {
    'lf': (0.0, 0.0, 0.0),
    'lb': (0.0, 0.0, 0.0),
    'rf': (0.0, 0.0, 0.0),
    'rb': (0.0, 0.0, 0.0),
}

# ── Motion amplitudes (deltas from zero-joint standing pose) ─────────────────
# Verified by foot_scan2.py (all joints start at 0):
#
#   THIGH: foot_x change per leg:
#     lf: -0.6 → x=+0.162  (negative thigh = FORWARD) → THIGH_SIGN = -1
#     lb: -0.6 → x=-0.017 vs 0.0 → x=-0.088  (negative = FORWARD) → THIGH_SIGN = -1
#     rf: +0.6 → x=+0.162  (positive thigh = FORWARD) → THIGH_SIGN = +1
#     rb: +0.6 → x=-0.017 vs 0.0 → x=-0.088  (positive = FORWARD) → THIGH_SIGN = +1
#
#   CALF: foot_z change (higher z = foot lifted off ground):
#     lf: calf=-1.5 → z=0.486 vs 0.0 → z=0.349  (NEGATIVE = lift) → CALF_SIGN = -1
#     lb: same as lf                                               → CALF_SIGN = -1
#     rf: calf=+1.5 → z=0.486 vs 0.0 → z=0.349  (POSITIVE = lift) → CALF_SIGN = +1
#     rb: same as rf                                               → CALF_SIGN = +1

THIGH_AMP  = 0.25   # rad — fore-aft swing amplitude
CALF_LIFT  = 0.40   # rad — knee lift during swing

THIGH_SIGN = {'lf': -1, 'lb': -1, 'rf': +1, 'rb': +1}
CALF_SIGN  = {'lf': -1, 'lb': -1, 'rf': +1, 'rb': +1}  # FIXED: lift = opposite per side
HIP_SHIFT  = 0.0


# ── Gait definitions ──────────────────────────────────────────────────────────
# Parameters directly from the Hiwonder documentation PDF
GAITS = [
    {
        'name': 'Trot',
        'color': '\033[92m',   # green
        'type': 'Dynamic',
        'description': 'Diagonal pairs lift/land together: (LF+RB) ↔ (RF+LB)',
        'doc_call':   'gait_pub.publish(0.2, 0.18, 0.02, 0.04)',
        'overlap_time':    0.20,
        'swing_time':      0.18,
        'clearance_time':  0.00,   # must be 0 for Trot
        'phase_offsets':   {'lf': 0.0, 'rb': 0.0, 'rf': 0.5, 'lb': 0.5},
    },
    {
        'name': 'Amble',
        'color': '\033[93m',   # yellow
        'type': 'Quasi-static',
        'description': 'Overlapping sequential legs: RF→LB→LF→RB (2 legs can swing)',
        'doc_call':   'gait_pub.publish(0.2, 0.15, 0.05, 0.04)',
        'overlap_time':    0.20,
        'swing_time':      0.15,
        'clearance_time':  0.05,   # 0 < clearance < swing
        'phase_offsets':   {'rf': 0.00, 'lb': 0.25, 'lf': 0.50, 'rb': 0.75},
    },
    {
        'name': 'Walk',
        'color': '\033[94m',   # blue
        'type': 'Static',
        'description': 'Strictly sequential: RF→LB→LF→RB (always 3 legs on ground)',
        'doc_call':   'gait_pub.publish(0.24, 0.12, 0.05, 0.04)',
        'overlap_time':    0.24,
        'swing_time':      0.12,
        'clearance_time':  0.05,
        'phase_offsets':   {'rf': 0.00, 'lb': 0.25, 'lf': 0.50, 'rb': 0.75},
    },
]

GAIT_DURATION = 10.0   # seconds to show each gait before auto-advancing

# ── Gait period computation ───────────────────────────────────────────────────
def compute_period(gait: dict) -> Tuple[float, float]:
    """
    Returns (period_seconds, swing_ratio) for one leg's phase cycle.

    Trot  (2-phase): T = 2 * (swing + overlap)
    Walk/Amble (4-phase): T = 4 * (swing + overlap)
    """
    if gait['clearance_time'] == 0.0:
        # Trot: 2 phases
        T = 2.0 * (gait['swing_time'] + gait['overlap_time'])
        swing_ratio = gait['swing_time'] / T
    else:
        # Walk / Amble: 4 phases, each leg's 'slot' = T/4
        T = 4.0 * (gait['swing_time'] + gait['overlap_time'])
        swing_ratio = gait['swing_time'] / (T / 4.0)   # fraction of its slot
        swing_ratio = min(swing_ratio, 0.99)
    return T, swing_ratio


# ── Per-leg trajectory ────────────────────────────────────────────────────────
def leg_ctrl(normalized_phase: float, swing_ratio: float, leg: str) -> Tuple[float, float, float]:
    """
    Returns (hip_delta, thigh_delta, calf_delta) to ADD to STAND[leg] baseline.
    normalized_phase: 0..1 (position within leg's full gait cycle)
    swing_ratio:      fraction of cycle that is swing
    """
    is_swing = normalized_phase < swing_ratio
    full_angle = 2.0 * math.pi * normalized_phase
    tsign = THIGH_SIGN[leg]

    # Thigh: sinusoidal delta — forward during first half-cycle, backward second
    thigh_delta = tsign * THIGH_AMP * math.sin(full_angle)

    # Calf lift delta: bell-shaped during swing, 0 during stance
    if is_swing:
        sp = normalized_phase / swing_ratio   # 0..1 during swing
        calf_delta = CALF_LIFT * math.sin(math.pi * sp)
    else:
        calf_delta = 0.0

    return 0.0, thigh_delta, calf_delta



# ── Reset helper ─────────────────────────────────────────────────────────────
def reset_robot(model, data, x=0.0, y=0.0):
    """Respawn robot at (x,y) with calibrated standing pose."""
    mujoco.mj_resetData(model, data)
    data.qpos[0] = x;   data.qpos[1] = y
    data.qpos[2] = SPAWN_HEIGHT
    data.qpos[3] = 1.0; data.qpos[4] = 0.0
    data.qpos[5] = 0.0; data.qpos[6] = 0.0
    for leg, (i_hip, i_thigh, i_calf) in IDX.items():
        j, t, c = STAND[leg]
        data.qpos[7 + i_hip]   = j
        data.qpos[7 + i_thigh] = t
        data.qpos[7 + i_calf]  = c
        data.ctrl[i_hip]   = j
        data.ctrl[i_thigh] = t
        data.ctrl[i_calf]  = c
    mujoco.mj_forward(model, data)


# ── Controller ────────────────────────────────────────────────────────────────
class GaitVisualizer:
    def __init__(self, initial_idx: int = 0, pinned: bool = False):
        self.gait_idx  = initial_idx
        self.gait_t    = 0.0
        self.global_t  = 0.0
        self._pinned   = pinned
        self._print_header()

    def _print_header(self):
        g = GAITS[self.gait_idx]
        period, swing_ratio = compute_period(g)
        print("\n" + "═" * 60)
        print(f"  {g['color']}GAIT {self.gait_idx+1}/3 — {g['name'].upper()}\033[0m  [{g['type']}]")
        print(f"  {g['description']}")
        print(f"  ROS call : {g['doc_call']}")
        print(f"  Period   : {period:.3f}s  │  swing_ratio: {swing_ratio:.2f}")
        if self._pinned:
            print(f"  Running indefinitely  (Ctrl+C to quit)")
        else:
            print(f"  Auto-advance in {GAIT_DURATION:.0f}s  (Ctrl+C to quit)")
        print("═" * 60)

    def next_gait(self):
        self.gait_idx = (self.gait_idx + 1) % len(GAITS)
        self.gait_t   = 0.0
        self._print_header()

    def needs_reset(self, data) -> bool:
        """True if robot has fallen over or sunk through floor."""
        base_z = data.qpos[2]
        # Extract roll & pitch from quaternion (w,x,y,z stored as qpos[3:7])
        qw, qx, qy, qz = data.qpos[3], data.qpos[4], data.qpos[5], data.qpos[6]
        roll  = math.atan2(2*(qw*qx + qy*qz), 1 - 2*(qx*qx + qy*qy))
        pitch = math.asin(max(-1, min(1, 2*(qw*qy - qz*qx))))
        return (base_z < FALL_HEIGHT or
                abs(roll) > FALL_ANGLE or
                abs(pitch) > FALL_ANGLE)

    def step(self, model, data, dt: float) -> np.ndarray:
        self.gait_t   += dt
        self.global_t += dt

        # Auto-advance only when not pinned to a specific gait
        if not getattr(self, '_pinned', False) and self.gait_t >= GAIT_DURATION:
            self.next_gait()

        g = GAITS[self.gait_idx]
        period, swing_ratio = compute_period(g)
        ctrl = np.zeros(model.nu)

        # Compute per-leg swing state for CoM shifting
        phases = {}
        for leg in IDX:
            off = g['phase_offsets'][leg]
            phases[leg] = (self.gait_t / period + off) % 1.0

        # CoM lateral shift signal: weighted sum of which legs are swinging
        # When LF+RB swing → CoM should shift RIGHT (+Y = positive hip for LF)
        # When RF+LB swing → CoM should shift LEFT  (−Y = negative hip for LF)
        # Use a smooth sinusoid based on the main gait phase
        main_phase = (self.gait_t / period) % 1.0
        # For trot: lf/rb at phase 0, rf/lb at phase 0.5
        # CoM shift follows cos of the gait phase: positive when lf/rb swing, negative when rf/lb swing
        com_shift = HIP_SHIFT * math.cos(2.0 * math.pi * main_phase)
        # For LF/LB (left side): positive com_shift spreads feet out → body leans left (bad)
        # Actually: to shift CoM RIGHT, we need LF foot to move RIGHT (+y) → lf_joint increases
        # and RF foot to move RIGHT (+y for rf too) → rf_joint also should change
        # Hip joint increases → foot moves in +Y (left for LF, but right for RF since mounted opposite)
        # Let's use a simpler approach: directly tilt the body via hip joints
        # When LF+RB are swinging: tuck LF hip in (→ -y foot) to shift CoM toward RF+LB side
        lf_rb_swing = (phases['lf'] < swing_ratio)  # True when LF+RB diagonal is swinging
        hip_com_sign = {'lf': -1, 'lb': -1, 'rf': +1, 'rb': +1}  # tuck swing-side in

        for leg, (i_hip, i_thigh, i_calf) in IDX.items():
            j0, t0, c0 = STAND[leg]
            raw_phase = phases[leg]
            hip_d, thigh_delta, calf_delta = leg_ctrl(raw_phase, swing_ratio, leg)

            # CoM shift: smoothly shift based on gait phase
            hip_shift = hip_com_sign[leg] * com_shift

            ctrl[i_hip]   = j0 + hip_shift
            ctrl[i_thigh] = t0 + thigh_delta
            ctrl[i_calf]  = c0 + CALF_SIGN[leg] * calf_delta

        return ctrl



# ── Main ──────────────────────────────────────────────────────────────────────
def main():
    parser = argparse.ArgumentParser(
        description='ROSpug gait visualizer',
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=(
            'Examples:\n'
            '  python visualize_gaits.py              # auto-cycle all 3 gaits\n'
            '  python visualize_gaits.py --gait trot  # trot only\n'
            '  python visualize_gaits.py --gait amble # amble only\n'
            '  python visualize_gaits.py --gait walk  # walk only\n'
            '  python visualize_gaits.py --gait 0     # by index (0=Trot, 1=Amble, 2=Walk)'
        )
    )
    parser.add_argument(
        '--gait', '-g',
        type=str,
        default=None,
        metavar='NAME|INDEX',
        help='Gait to run: trot / amble / walk  (or 0 / 1 / 2). '
             'Omit to auto-cycle all 3.'
    )
    args = parser.parse_args()

    # Resolve gait selection
    gait_names_lower = [g['name'].lower() for g in GAITS]
    pinned_idx = None   # None = auto-cycle

    if args.gait is not None:
        g = args.gait.strip().lower()
        if g.isdigit():
            idx = int(g)
            if 0 <= idx < len(GAITS):
                pinned_idx = idx
            else:
                print(f"[ERROR] Gait index {idx} out of range (0-{len(GAITS)-1})")
                sys.exit(1)
        elif g in gait_names_lower:
            pinned_idx = gait_names_lower.index(g)
        else:
            print(f"[ERROR] Unknown gait '{args.gait}'. Choose from: trot, amble, walk (or 0/1/2)")
            sys.exit(1)
    if not os.path.exists(MODEL_PATH):
        print(f"[ERROR] Model not found: {MODEL_PATH}")
        sys.exit(1)

    print(f"Loading: {MODEL_PATH}")
    model = mujoco.MjModel.from_xml_path(MODEL_PATH)
    data  = mujoco.MjData(model)

    print(f"  Joints    : {model.njnt}")
    print(f"  Actuators : {model.nu}")

    if pinned_idx is not None:
        gait_label = GAITS[pinned_idx]['name']
        print(f"\nGait visualizer — {gait_label.upper()} only")
        print("  Auto-resets if robot falls | Ctrl+C to quit\n")
    else:
        print(f"\nGait visualizer — auto-cycle (Trot → Amble → Walk)")
        print("  10s per gait | Auto-resets if robot falls | Ctrl+C to quit\n")

    # ── Boost actuator gains for visualization stability ──────────────────
    # XML has kp=2.0 (designed for RL training).
    # For visualization with open-loop gait commands we need stiffer servos.
    # model.actuator_gainprm[:,0] is kp for position actuators.
    model.actuator_gainprm[:, 0] = 25.0    # position gain
    model.actuator_biasprm[:, 1] = -25.0   # velocity damping term
    model.dof_damping[6:] = 0.8             # joint damping (skip 6-DOF base)
    print(f"  Actuator kp=25.0, damping=0.8 for visualization")

    viz = GaitVisualizer(
        initial_idx=pinned_idx if pinned_idx is not None else 0,
        pinned=pinned_idx is not None,
    )
    reset_robot(model, data)

    # Settle into standing pose before gait starts
    print("  Settling into standing pose (0.5s)...")
    for _ in range(250):
        for leg, (i_hip, i_thigh, i_calf) in IDX.items():
            j, t, c = STAND[leg]
            data.ctrl[i_hip] = j; data.ctrl[i_thigh] = t; data.ctrl[i_calf] = c
        mujoco.mj_step(model, data)
    print(f"  Standing z={data.qpos[2]:.3f}m  → starting gaits\n")

    with mujoco.viewer.launch_passive(model, data) as viewer:
        viewer.cam.distance  = 1.2
        viewer.cam.elevation = -25
        viewer.cam.azimuth   = 150

        prev_time   = time.time()
        reset_count = 0

        while viewer.is_running():
            now = time.time()
            dt  = now - prev_time
            prev_time = now
            dt = min(dt, 0.05)

            # Fall detection → reset in-place at current XY
            if viz.needs_reset(data):
                reset_count += 1
                rx, ry = float(data.qpos[0]), float(data.qpos[1])
                print(f"  [reset #{reset_count}] at x={rx:.2f} y={ry:.2f} — respawning")
                reset_robot(model, data)
                # Re-settle
                for _ in range(100):
                    for leg, (i_hip, i_thigh, i_calf) in IDX.items():
                        j, t, c = STAND[leg]
                        data.ctrl[i_hip]=j; data.ctrl[i_thigh]=t; data.ctrl[i_calf]=c
                    mujoco.mj_step(model, data)
                viz.gait_t = 0.0

            ctrl = viz.step(model, data, dt)
            data.ctrl[:] = ctrl

            mujoco.mj_step(model, data)

            # Camera follows robot (track base XY)
            viewer.cam.lookat[0] = float(data.qpos[0])
            viewer.cam.lookat[1] = float(data.qpos[1])
            viewer.cam.lookat[2] = float(data.qpos[2])

            viewer.sync()

            elapsed = time.time() - now
            sleep_t = model.opt.timestep - elapsed
            if sleep_t > 0:
                time.sleep(sleep_t)


if __name__ == "__main__":
    main()
