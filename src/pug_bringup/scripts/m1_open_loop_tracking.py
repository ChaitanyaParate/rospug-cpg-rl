#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
m1_open_loop_tracking.py — M1 Open-Loop Calf Tracking Experiment
=================================================================
Measures the MAE of the naive linear PWM mapping versus the per-leg
cubic-corrected mapping on the actual hardware four-bar calf linkage.

At each commanded setpoint the script:
  1. Converts the target angle via the current mapping (linear or cubic).
  2. Sends the servo command and waits 500 ms to fully settle.
  3. Reads back the servo encoder position (diagnostic only).
  4. PAUSES and asks YOU to read the output link angle from a protractor.
  5. Records your protractor reading as the ground-truth actual angle.

The protractor reading is completely independent of any polynomial model —
it is the only valid ground truth for the four-bar output link angle.

Usage (one leg per run, robot suspended, ROS bringup active):
    python3 m1_open_loop_tracking.py --leg FL
    python3 m1_open_loop_tracking.py --leg FR
    python3 m1_open_loop_tracking.py --leg BL
    python3 m1_open_loop_tracking.py --leg BR
    python3 m1_open_loop_tracking.py --merge    # global summary + plot

Results: <LEG>_tracking_result.json
Summary: m1_tracking_summary.json
Plot:    m1_tracking_plot.png

Servo IDs (from collect_actuator_data.py / pug_rl_node.py):
    FL_calf = 6,  FR_calf = 3,  BL_calf = 12,  BR_calf = 9

Safe limits (physical end-stops with 30 PWM safety buffer applied):
    FL: (400, 630),  FR: (370, 660),  BL: (385, 590),  BR: (375, 620)
"""

import argparse
import json
import math
import os
import sys
import time

import numpy as np

# ── Paths ──────────────────────────────────────────────────────────────────────
_SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
RESULTS_DIR  = _SCRIPT_DIR

# ── Servo constants (mirrors pug_rl_node.py / bench_hardware_limits.py) ───────
# 240° / 1000 PWM units  (HTS-30HS spec)
RAD_PER_UNIT = 4.1887902047863905 / 1000.0   # rad per PWM unit
RAD_TO_PWM   = 1000.0 / 4.1887902047863905   # PWM units per rad

# Calf servo IDs
CALF_SERVO_ID = {"FL": 6, "FR": 3, "BL": 12, "BR": 9}

# Calf servo neutral PWM (all 500 — the polynomial neutrals differ from thigh/hip)
CALF_NEUTRAL = {"FL": 500, "FR": 500, "BL": 500, "BR": 500}

# Safe PWM limits for each calf servo (physical end-stops minus 30 PWM buffer)
# Source: bench_hardware_limits.py SAFE_LIMITS + _BUF=30
SAFE_LIMITS = {
    "FL": (400, 630),   # servo 6:  physical (370, 660)  − 30 buffer
    "FR": (370, 660),   # servo 3:  physical (340, 690)  − 30 buffer
    "BL": (385, 590),   # servo 12: physical (355, 620)  − 30 buffer
    "BR": (375, 620),   # servo 9:  physical (345, 650)  − 30 buffer
}

# Sign of the calf-thigh angle vs commanded angle relationship.
# For FL/BL: abs_angle = neutral + cmd  →  positive cmd → higher calf-thigh angle → sign=+1
# For FR/BR: abs_angle = neutral - cmd  →  positive cmd → lower  calf-thigh angle → sign=-1
# Derivation: see cubic_rad_to_pwm() and pug_rl_node.py _action_to_pwm().
CALF_ANGLE_SIGN = {"FL": +1, "FR": -1, "BL": +1, "BR": -1}

# All 12 servo neutrals (for resetting non-calf servos between arms)
ALL_NEUTRALS = {
    1: 500,  2: 300,  3: 500,   # FR: hip, thigh, calf
    4: 500,  5: 700,  6: 500,   # FL: hip, thigh, calf
    7: 500,  8: 300,  9: 500,   # BR: hip, thigh, calf
   10: 500, 11: 700, 12: 500,   # BL: hip, thigh, calf
}

# ── Experiment parameters ──────────────────────────────────────────────────────
# 11 setpoints: -0.5 → +0.5 rad in 0.1 rad steps (ascending sweep)
SETPOINTS_RAD = [round(x * 0.1, 1) for x in range(-5, 6)]   # -0.5..+0.5

SETTLE_S = 0.5    # seconds to wait after command before asking for protractor reading


# ══════════════════════════════════════════════════════════════════════════════
# PWM Mappings
# ══════════════════════════════════════════════════════════════════════════════

def linear_rad_to_pwm(angle_rad: float, leg: str) -> float:
    """Naive linear mapping: assumes servo shaft angle == output link angle.
    This is the baseline 'before' mapping. It ignores the four-bar non-linearity.
    """
    return angle_rad * RAD_TO_PWM + CALF_NEUTRAL[leg]


def cubic_rad_to_pwm(angle_rad: float, leg: str) -> float:
    """Cubic-corrected mapping: inverse OLS polynomial (Angle → PWM).
    Exact copy of rad_to_calf_pwm() from pug_rl_node.py (lines 289-323).
    This is the 'after' mapping currently deployed on the robot.
    """
    # The polynomial operates on the absolute output link angle in degrees.
    # The RL command (angle_rad) is relative to the neutral output link angle at PWM 500.
    # We first compute the absolute output link angle, then invert via the polynomial.
    neutral_angle_rad = cubic_pwm_to_rad(CALF_NEUTRAL[leg], leg)
    if leg in ("FL", "BL"):
        abs_angle_rad = neutral_angle_rad + angle_rad   # FL/BL: positive ctrl → angle up
    else:
        abs_angle_rad = neutral_angle_rad - angle_rad   # FR/BR: positive ctrl → angle down

    deg = math.degrees(abs_angle_rad)

    if leg == "FL":
        return (
            (-1.692589e-04) * deg**3
            + ( 3.957528e-02) * deg**2
            + (-6.740575e+00) * deg
            + 874.9579
        )
    elif leg == "FR":
        return (
            ( 1.072350e-04) * deg**3
            + (-3.004986e-02) * deg**2
            + ( 6.277253e+00) * deg
            + 133.0520
        )
    elif leg == "BL":
        return (
            ( 4.259231e-04) * deg**3
            + (-1.121981e-01) * deg**2
            + ( 5.751157e+00) * deg
            + 549.7928
        )
    elif leg == "BR":
        return (
            (-1.361909e-04) * deg**3
            + ( 3.621880e-02) * deg**2
            + ( 6.956334e-01) * deg
            + 276.7853
        )
    return float(CALF_NEUTRAL[leg])


def cubic_pwm_to_rad(pwm: float, leg: str) -> float:
    """Forward model: servo PWM → output link angle (rad).
    Exact copy of calf_pwm_to_rad() from pug_rl_node.py (lines 326-362).
    Used to compute the neutral reference angle at PWM=500.
    NOTE: This is a diagnostic conversion — NOT used for MAE calculation.
          The protractor reading is the ground-truth actual angle.
    """
    if leg == "FL":
        deg = (
            ( 7.368486e-07) * pwm**3
            + (-1.127833e-03) * pwm**2
            + ( 3.029763e-01) * pwm
            + 118.9957
        )
    elif leg == "FR":
        deg = (
            (-5.544683e-07) * pwm**3
            + ( 9.050995e-04) * pwm**2
            + (-2.057977e-01) * pwm
            + 26.58375
        )
    elif leg == "BL":
        deg = (
            (-2.402947e-06) * pwm**3
            + ( 3.438906e-03) * pwm**2
            + (-1.882959e+00) * pwm
            + 464.5145
        )
    elif leg == "BR":
        deg = (
            ( 5.895320e-07) * pwm**3
            + (-9.701379e-04) * pwm**2
            + ( 7.876609e-01) * pwm
            - 143.3346
        )
    else:
        deg = 80.63
    return math.radians(deg)


def clamp_pwm(pwm: float, leg: str) -> int:
    lo, hi = SAFE_LIMITS[leg]
    return int(max(lo, min(hi, round(pwm))))


# ══════════════════════════════════════════════════════════════════════════════
# ROS Interface
# ══════════════════════════════════════════════════════════════════════════════

def setup_ros():
    import rospy
    from ros_robot_controller.msg import SetBusServoState, BusServoState, GetBusServoCmd
    from ros_robot_controller.srv import GetBusServoState
    from std_msgs.msg import UInt16

    rospy.init_node("m1_open_loop_tracking", anonymous=True)

    pub = rospy.Publisher(
        "/ros_robot_controller/bus_servo/set_state",
        SetBusServoState,
        queue_size=10,
    )
    rospy.loginfo("[M1] Waiting for bus servo service...")
    rospy.wait_for_service("/ros_robot_controller/bus_servo/get_state")
    srv = rospy.ServiceProxy(
        "/ros_robot_controller/bus_servo/get_state", GetBusServoState
    )
    rospy.sleep(1.0)
    print("[M1] ROS connected.")
    return pub, srv


def send_all_neutral(pub, settle_s: float = 3.0):
    """Command all 12 servos to their neutral positions and wait to settle."""
    import rospy
    from ros_robot_controller.msg import SetBusServoState, BusServoState

    m = SetBusServoState()
    m.duration = 0.8   # smooth 800ms move to neutral
    for sid, pos in ALL_NEUTRALS.items():
        s = BusServoState()
        s.present_id = [1, sid]
        s.position   = [1, pos]
        m.state.append(s)
    pub.publish(m)
    print(f"  → All servos → neutral. Settling {settle_s:.0f}s ...", end="", flush=True)
    rospy.sleep(settle_s)
    print(" ready.")


def send_servo(pub, servo_id: int, pwm: int, duration: float = 0.3):
    """Command a single servo to a PWM position."""
    import rospy
    from ros_robot_controller.msg import SetBusServoState, BusServoState

    m = SetBusServoState()
    m.duration = duration
    s = BusServoState()
    s.present_id = [1, servo_id]
    s.position   = [1, pwm]
    m.state = [s]
    pub.publish(m)
    rospy.sleep(duration + SETTLE_S)   # move time + extra settle


def read_servo(srv, servo_id: int):
    """Read back servo encoder position. Returns PWM int or None on failure."""
    from ros_robot_controller.msg import GetBusServoCmd
    c = GetBusServoCmd()
    c.id = servo_id
    c.get_position = 1
    try:
        r = srv([c])
        if r.success and r.state and r.state[0].position:
            return r.state[0].position[0]
    except Exception:
        pass
    return None


# ══════════════════════════════════════════════════════════════════════════════
# Interactive CLI helpers
# ══════════════════════════════════════════════════════════════════════════════

DIVIDER = "═" * 60

def prompt_enter(msg: str):
    input(f"\n  ▶  {msg}  [Press Enter to continue] ")


def prompt_float(prompt_text: str) -> float:
    while True:
        raw = input(f"  ▶  {prompt_text}: ").strip()
        try:
            return float(raw)
        except ValueError:
            print("     Invalid — please enter a number (e.g. -24.5 or 17.0).")


# ══════════════════════════════════════════════════════════════════════════════
# Single arm run
# ══════════════════════════════════════════════════════════════════════════════

def run_arm(pub, srv, leg: str, arm_label: str, mapping_fn,
            neutral_abs_deg: float) -> list:
    """
    Step through all setpoints for one mapping arm (linear or cubic).
    At each setpoint: command servo, wait, read encoder, ask for protractor.

    Measurement convention:
      You measure the ABSOLUTE calf-thigh angle from the protractor (e.g. 85°).
      The script converts this to a delta-from-neutral with the correct sign:
        FL/BL: delta = actual_abs - neutral_abs   (positive cmd → higher calf-thigh)
        FR/BR: delta = neutral_abs - actual_abs   (positive cmd → lower  calf-thigh)
      Error = cmd_deg - delta_deg.

    Returns list of sample dicts.
    """
    sid  = CALF_SERVO_ID[leg]
    sign = CALF_ANGLE_SIGN[leg]   # +1 for FL/BL, -1 for FR/BR
    samples = []

    print(f"\n{DIVIDER}")
    print(f"  [{leg} | Arm: {arm_label}]  {len(SETPOINTS_RAD)} setpoints")
    print(f"  Neutral calf-thigh angle: {neutral_abs_deg:.1f}°")
    print(DIVIDER)

    for i, angle_cmd_rad in enumerate(SETPOINTS_RAD):
        angle_cmd_deg = math.degrees(angle_cmd_rad)

        # Compute PWM for this mapping
        pwm_float = mapping_fn(angle_cmd_rad, leg)
        pwm_cmd   = clamp_pwm(pwm_float, leg)
        clamped   = (pwm_cmd != int(round(pwm_float)))

        # Expected absolute calf-thigh angle for this setpoint
        expected_abs_deg = neutral_abs_deg + sign * angle_cmd_deg

        # Send command and settle
        send_servo(pub, sid, pwm_cmd)

        # Read back servo encoder (diagnostic only — NOT the actual angle)
        pwm_actual = read_servo(srv, sid)

        # Print setpoint header
        print(f"\n{DIVIDER}")
        print(f"  [{leg} | {arm_label} | Setpoint {i+1}/{len(SETPOINTS_RAD)}]")
        print(f"  Commanded angle  : {angle_cmd_rad:+.3f} rad  ({angle_cmd_deg:+.1f}°)")
        print(f"  Expected calf-thigh angle: {expected_abs_deg:.1f}°  (neutral {neutral_abs_deg:.1f}° {'+' if sign>0 else '-'} {abs(angle_cmd_deg):.1f}°)")
        print(f"  PWM sent         : {pwm_cmd}" + ("  ← CLAMPED by safe limits!" if clamped else ""))
        if pwm_actual is not None:
            print(f"  Servo readback   : {pwm_actual}  (diagnostic — not used for MAE)")
        else:
            print(f"  Servo readback   : [read failed]")
        print(f"{'-'*60}")
        print(f"  ▶ Read the ABSOLUTE calf-thigh angle from your protractor.")
        print(f"    (The angle between the calf and thigh segments, e.g. 85°)")

        # Manual protractor entry — ABSOLUTE calf-thigh angle
        actual_abs_deg = prompt_float(f"Enter calf-thigh angle (absolute degrees, e.g. 85.0)")

        # Convert to delta-from-neutral with correct sign, then compute error
        delta_deg = sign * (actual_abs_deg - neutral_abs_deg)
        error_deg = angle_cmd_deg - delta_deg

        sample = {
            "setpoint_idx"       : i + 1,
            "cmd_rad"            : round(angle_cmd_rad, 4),
            "cmd_deg"            : round(angle_cmd_deg, 2),
            "pwm_cmd"            : pwm_cmd,
            "pwm_cmd_unclamped"  : round(pwm_float, 1),
            "pwm_actual"         : pwm_actual,
            "neutral_abs_deg"    : round(neutral_abs_deg, 2),
            "actual_abs_deg"     : round(actual_abs_deg, 2),
            "expected_abs_deg"   : round(expected_abs_deg, 2),
            "delta_deg"          : round(delta_deg, 2),
            "error_deg"          : round(error_deg, 2),
        }
        samples.append(sample)
        print(f"  Recorded: cmd={angle_cmd_deg:+.1f}°  calf-thigh={actual_abs_deg:.1f}°  "
              f"expected={expected_abs_deg:.1f}°  error={error_deg:+.2f}°")

    return samples


# ══════════════════════════════════════════════════════════════════════════════
# Statistics
# ══════════════════════════════════════════════════════════════════════════════

def compute_stats(samples: list) -> dict:
    errors = [abs(s["error_deg"]) for s in samples]
    return {
        "mae_deg" : round(float(np.mean(errors)),  3),
        "rmse_deg": round(float(np.sqrt(np.mean(np.array(errors)**2))), 3),
        "max_err_deg" : round(float(np.max(errors)),  3),
        "n_samples"   : len(samples),
    }


def print_arm_summary(leg: str, arm_label: str, stats: dict):
    print(f"\n  [{leg} | {arm_label}]  "
          f"MAE={stats['mae_deg']:.2f}°  "
          f"RMSE={stats['rmse_deg']:.2f}°  "
          f"MaxErr={stats['max_err_deg']:.2f}°")


# ══════════════════════════════════════════════════════════════════════════════
# Per-leg main
# ══════════════════════════════════════════════════════════════════════════════

def run_leg(leg: str):
    os.makedirs(RESULTS_DIR, exist_ok=True)
    out_path = os.path.join(RESULTS_DIR, f"{leg}_tracking_result.json")

    print(f"\n{'═'*60}")
    print(f"  M1 Open-Loop Tracking Experiment — {leg} calf")
    print(f"{'═'*60}")
    print(f"  Servo ID      : {CALF_SERVO_ID[leg]}")
    print(f"  Safe PWM      : {SAFE_LIMITS[leg]}")
    print(f"  Setpoints     : {len(SETPOINTS_RAD)}  ({SETPOINTS_RAD[0]} → {SETPOINTS_RAD[-1]} rad)")
    print(f"  Settle time   : {SETTLE_S*1000:.0f} ms per setpoint")
    print(f"  Total readings: {len(SETPOINTS_RAD) * 2}  (11 × 2 arms)")
    print()
    print("  SETUP CHECKLIST:")
    print("  [ ] Robot suspended — all legs hanging free, no ground contact")
    print("  [ ] ROS bringup running (roslaunch pug_bringup start.launch)")
    print(f"  [ ] Protractor ready, positioned next to {leg} calf output link")
    print(f"  [ ] 0° mark = output link position when servo is at PWM {CALF_NEUTRAL[leg]} (neutral)")

    prompt_enter("Confirm setup complete and press Enter to initialise ROS")

    pub, srv = setup_ros()

    # ── Go to neutral and read calibration angle ───────────────────────────────
    print("\n[M1] Commanding all servos to neutral ...")
    send_all_neutral(pub, settle_s=3.0)

    print(f"\n{DIVIDER}")
    print(f"  CALIBRATION — {leg} calf at neutral (PWM {CALF_NEUTRAL[leg]})")
    print(f"  The servo is now at its neutral position.")
    print(f"  Read the ABSOLUTE calf-thigh angle from your protractor.")
    print(f"  This is the angle between the calf and thigh segments right now.")
    print(f"  It will be used as the 0-reference for all subsequent setpoints.")
    print(DIVIDER)
    neutral_abs_deg = prompt_float("Enter neutral calf-thigh angle from protractor (e.g. 85.0)")
    print(f"  ✓ Neutral set to {neutral_abs_deg:.1f}°  (all setpoints measured relative to this)")

    # ══════════════════════════════════════════════════════════════════
    # ARM A — Linear mapping
    # ══════════════════════════════════════════════════════════════════
    print(f"\n{'═'*60}")
    print(f"  Starting ARM A: LINEAR mapping")
    print(f"  pwm = angle_rad × {RAD_TO_PWM:.2f} + {CALF_NEUTRAL[leg]}")
    print(f"{'═'*60}")
    prompt_enter("Press Enter to start Arm A (Linear)")

    samples_linear = run_arm(pub, srv, leg, "LINEAR", linear_rad_to_pwm, neutral_abs_deg)
    stats_linear   = compute_stats(samples_linear)
    print_arm_summary(leg, "LINEAR", stats_linear)

    # Return to neutral between arms
    print("\n[M1] Returning to neutral before Arm B ...")
    send_all_neutral(pub, settle_s=3.0)

    # Re-read neutral for Arm B (servo returned to neutral; user re-confirms angle)
    print("\n[M1] Returning to neutral before Arm B ...")
    send_all_neutral(pub, settle_s=3.0)
    print(f"\n{DIVIDER}")
    print(f"  CALIBRATION — re-read neutral for Arm B")
    print(f"  Servo is back at neutral (PWM {CALF_NEUTRAL[leg]}).")
    print(f"  Re-read the calf-thigh angle to catch any protractor drift.")
    print(DIVIDER)
    neutral_abs_deg_b = prompt_float("Re-enter neutral calf-thigh angle for Arm B (e.g. 85.0)")
    print(f"  ✓ Arm B neutral set to {neutral_abs_deg_b:.1f}°")

    # ══════════════════════════════════════════════════════════════════
    # ARM B — Cubic mapping
    # ══════════════════════════════════════════════════════════════════
    print(f"\n{'═'*60}")
    print(f"  Starting ARM B: CUBIC-CORRECTED mapping")
    print(f"  Uses per-leg OLS inverse polynomial (Angle → PWM) from pug_rl_node.py")
    print(f"{'═'*60}")

    samples_cubic = run_arm(pub, srv, leg, "CUBIC", cubic_rad_to_pwm, neutral_abs_deg_b)
    stats_cubic   = compute_stats(samples_cubic)
    print_arm_summary(leg, "CUBIC", stats_cubic)

    # Return to neutral at end
    send_all_neutral(pub, settle_s=2.0)

    # ── Print leg summary ──────────────────────────────────────────────────────
    improvement = (
        100.0 * (stats_linear["mae_deg"] - stats_cubic["mae_deg"]) / stats_linear["mae_deg"]
        if stats_linear["mae_deg"] > 0 else 0.0
    )
    print(f"\n{DIVIDER}")
    print(f"  [{leg}] COMPLETE")
    print(f"  Linear MAE  = {stats_linear['mae_deg']:.2f}°")
    print(f"  Cubic  MAE  = {stats_cubic['mae_deg']:.2f}°")
    print(f"  Improvement = {improvement:.0f}%")
    print(DIVIDER)

    # ── Save JSON ──────────────────────────────────────────────────────────────
    result = {
        "leg"             : leg,
        "servo_id"        : CALF_SERVO_ID[leg],
        "timestamp"       : time.strftime("%Y-%m-%dT%H:%M:%S"),
        "setpoints_rad"   : SETPOINTS_RAD,
        "settle_s"        : SETTLE_S,
        "measurement_note": (
            "actual_abs_deg is the absolute calf-thigh angle read from the protractor. "
            "error_deg = cmd_deg - sign*(actual_abs_deg - neutral_abs_deg), "
            f"where sign={CALF_ANGLE_SIGN[leg]} for {leg}."
        ),
        "neutral_abs_deg_arm_a": neutral_abs_deg,
        "neutral_abs_deg_arm_b": neutral_abs_deg_b,
        "arms": {
            "linear": {
                "description": "Naive linear mapping: pwm = angle_rad * RAD_TO_PWM + neutral",
                **stats_linear,
                "samples": samples_linear,
            },
            "cubic": {
                "description": "Cubic-corrected mapping: per-leg OLS inverse polynomial (pug_rl_node.py)",
                **stats_cubic,
                "samples": samples_cubic,
            },
        },
    }

    with open(out_path, "w") as f:
        json.dump(result, f, indent=2)
    print(f"\n  ✅  Saved: {out_path}")
    print(f"  Next: run --leg FR, --leg BL, --leg BR, then --merge")


# ══════════════════════════════════════════════════════════════════════════════
# Merge mode
# ══════════════════════════════════════════════════════════════════════════════

def run_merge():
    print(f"\n{'═'*60}")
    print(f"  M1 — Merge & Global Summary")
    print(f"{'═'*60}")

    legs   = ["FL", "FR", "BL", "BR"]
    rows   = []
    all_linear_errs = []
    all_cubic_errs  = []

    for leg in legs:
        path = os.path.join(RESULTS_DIR, f"{leg}_tracking_result.json")
        if not os.path.exists(path):
            print(f"  WARN: {leg}_tracking_result.json not found — skipping.")
            continue
        with open(path) as f:
            data = json.load(f)
        lin  = data["arms"]["linear"]
        cub  = data["arms"]["cubic"]
        rows.append({
            "leg"        : leg,
            "linear_mae" : lin["mae_deg"],
            "cubic_mae"  : cub["mae_deg"],
            "improvement": round(100*(lin["mae_deg"]-cub["mae_deg"])/lin["mae_deg"], 1),
            "linear_rmse": lin["rmse_deg"],
            "cubic_rmse" : cub["rmse_deg"],
            "n_samples"  : lin["n_samples"],
        })
        all_linear_errs.extend([abs(s["error_deg"]) for s in lin["samples"]])
        all_cubic_errs.extend([abs(s["error_deg"])  for s in cub["samples"]])

    if not rows:
        print("  ERROR: No result files found. Run --leg FL/FR/BL/BR first.")
        sys.exit(1)

    global_linear_mae = round(float(np.mean(all_linear_errs)), 3)
    global_cubic_mae  = round(float(np.mean(all_cubic_errs)),  3)
    global_improvement = round(100*(global_linear_mae - global_cubic_mae)/global_linear_mae, 1)

    # Print table
    print(f"\n  {'Leg':<6} | {'Linear MAE':>10} | {'Cubic MAE':>9} | {'Improvement':>11}")
    print(f"  {'─'*6}─+─{'─'*10}─+─{'─'*9}─+─{'─'*11}")
    for r in rows:
        print(f"  {r['leg']:<6} | {r['linear_mae']:>9.2f}° | {r['cubic_mae']:>8.2f}° | {r['improvement']:>10.0f}%")
    print(f"  {'─'*6}─+─{'─'*10}─+─{'─'*9}─+─{'─'*11}")
    print(f"  {'GLOBAL':<6} | {global_linear_mae:>9.2f}° | {global_cubic_mae:>8.2f}° | {global_improvement:>10.0f}%")

    # Save summary JSON
    summary = {
        "timestamp"        : time.strftime("%Y-%m-%dT%H:%M:%S"),
        "global_linear_mae_deg": global_linear_mae,
        "global_cubic_mae_deg" : global_cubic_mae,
        "global_improvement_pct": global_improvement,
        "per_leg"          : rows,
    }
    summary_path = os.path.join(RESULTS_DIR, "m1_tracking_summary.json")
    with open(summary_path, "w") as f:
        json.dump(summary, f, indent=2)
    print(f"\n  ✅  Saved summary: {summary_path}")

    # ── Matplotlib plot (error vs commanded angle, three-way comparison) ────────
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        import matplotlib.ticker as ticker

        C_LIN = "#e05252"   # red    — naive linear
        C_NEG = "#e08c30"   # orange — negated linear
        C_CUB = "#3a7fc1"   # blue   — cubic-corrected

        SIGN_MAP = {"FL": +1, "FR": -1, "BL": +1, "BR": -1}
        SETPOINTS_DEG = [round(math.degrees(r), 1)
                         for r in [-0.5, -0.4, -0.3, -0.2, -0.1,
                                    0.0,  0.1,  0.2,  0.3,  0.4,  0.5]]

        fig, axes = plt.subplots(2, 2, figsize=(14, 10), sharey=False)
        fig.suptitle(
            f"M1 Open-Loop Calf Tracking — Tracking Error vs Commanded Angle\n"
            f"Global MAE:  Linear={global_linear_mae:.2f}°  "
            f"|  Cubic={global_cubic_mae:.2f}°  "
            f"(Cubic improvement {global_improvement:.0f}%)",
            fontsize=13, fontweight="bold",
        )
        axes_flat = axes.flatten()

        for idx, leg in enumerate(legs):
            path = os.path.join(RESULTS_DIR, f"{leg}_tracking_result.json")
            if not os.path.exists(path):
                continue
            with open(path) as f:
                data = json.load(f)
            ax = axes_flat[idx]

            lin_samples = data["arms"]["linear"]["samples"]
            cub_samples = data["arms"]["cubic"]["samples"]
            neutral_a   = data["neutral_abs_deg_arm_a"]
            sign        = SIGN_MAP[leg]

            cmd_deg = [s["cmd_deg"]   for s in lin_samples]
            err_lin = [s["error_deg"] for s in lin_samples]
            err_cub = [s["error_deg"] for s in cub_samples]

            # negated-linear: pwm = -angle_rad * RAD_TO_PWM + 500 (direction fixed, still linear).
            # At setpoint i, the negated-linear PWM equals the linear arm's PWM at the *mirrored*
            # setpoint (n-1-i), so we re-use those physical readings as the ground truth.
            n_s = len(lin_samples)
            err_neg = []
            for i, s in enumerate(lin_samples):
                mirror_actual = lin_samples[n_s - 1 - i]["actual_abs_deg"]
                delta_neg = sign * (mirror_actual - neutral_a)
                err_neg.append(s["cmd_deg"] - delta_neg)
            neg_mae = round(float(np.mean([abs(e) for e in err_neg])), 3)

            # ── reference lines ───────────────────────────────────────────
            ax.axhline(0, color="k", linewidth=0.8, linestyle="--", alpha=0.45)
            ax.axhspan(-1, 1, color="#bbbbbb", alpha=0.12, label="±1° band")

            # ── three series ───────────────────────────────────────────────
            ax.plot(cmd_deg, err_lin, "o-",
                    color=C_LIN, linewidth=1.8, markersize=6, zorder=5,
                    label=f"Linear       MAE={data['arms']['linear']['mae_deg']:.2f}°")
            ax.plot(cmd_deg, err_neg, "s-",
                    color=C_NEG, linewidth=1.8, markersize=6, zorder=5,
                    label=f"−1×Linear  MAE={neg_mae:.2f}°")
            ax.plot(cmd_deg, err_cub, "^-",
                    color=C_CUB, linewidth=1.8, markersize=6, zorder=6,
                    label=f"Cubic        MAE={data['arms']['cubic']['mae_deg']:.2f}°")

            ax.set_title(
                f"{leg} calf  (servo {data['servo_id']})\n"
                f"neutral={neutral_a}°  sign={sign:+d}",
                fontsize=10,
            )
            ax.set_xlabel("Commanded angle (°)", fontsize=9)
            ax.set_ylabel("Error = cmd − actual  (°)", fontsize=9)
            ax.set_xticks(SETPOINTS_DEG)
            ax.xaxis.set_major_formatter(ticker.FormatStrFormatter("%.0f°"))
            ax.tick_params(axis="x", labelrotation=45, labelsize=8)
            ax.legend(fontsize=8, loc="upper left")
            ax.grid(True, alpha=0.25)

        plt.tight_layout()
        plot_path = os.path.join(RESULTS_DIR, "m1_tracking_plot.png")
        plt.savefig(plot_path, dpi=150, bbox_inches="tight")
        plt.close()
        print(f"  ✅  Saved plot:    {plot_path}")

    except ImportError:
        print("  WARN: matplotlib not available — skipping plot.")
        print("        Install with: pip install matplotlib")
        print("        Or run --merge on your laptop after scp'ing the JSON files.")


# ══════════════════════════════════════════════════════════════════════════════
# Entry point
# ══════════════════════════════════════════════════════════════════════════════

def main():
    parser = argparse.ArgumentParser(
        description="M1 Open-Loop Calf Tracking Experiment",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=__doc__,
    )
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument("--leg",   choices=["FL", "FR", "BL", "BR"],
                       help="Run experiment for one calf leg.")
    group.add_argument("--merge", action="store_true",
                       help="Merge all 4 leg results into global summary + plot.")
    args = parser.parse_args()

    if args.merge:
        run_merge()
    else:
        run_leg(args.leg)


if __name__ == "__main__":
    main()
